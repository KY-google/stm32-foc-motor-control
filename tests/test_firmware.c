/* Host unit tests for the portable firmware core.
   Build/run: make test */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "foc_math.h"
#include "pi_controller.h"
#include "svpwm.h"
#include "fault_manager.h"
#include "telemetry.h"
#include "foc_controller.h"
#include "motor_params.h"

static int failures = 0;
static int checks = 0;

#define CHECK(cond, msg) do { \
    checks++; \
    if (!(cond)) { \
        printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, msg); \
        failures++; \
    } \
} while (0)

#define CHECK_NEAR(a, b, tol, msg) \
    CHECK(fabsf((a) - (b)) <= (tol), msg)

static void test_transforms(void)
{
    /* Balanced three-phase set at theta = 0.7 rad, id=1, iq=3.
       Go dq -> alpha-beta -> abc (two phases) -> Clarke -> Park and
       expect the original dq back. */
    float theta = 0.7f;
    dq_t dq = { 1.0f, 3.0f };
    alpha_beta_t ab = inverse_park_transform(dq, sinf(theta),
                                             cosf(theta));
    float ia = ab.alpha;
    float ib = -0.5f * ab.alpha + 0.8660254f * ab.beta;
    alpha_beta_t ab2 = clarke_transform(ia, ib);
    dq_t dq2 = park_transform(ab2, sinf(theta), cosf(theta));
    CHECK_NEAR(ab2.alpha, ab.alpha, 1e-5f, "clarke alpha round-trip");
    CHECK_NEAR(ab2.beta, ab.beta, 1e-5f, "clarke beta round-trip");
    CHECK_NEAR(dq2.d, dq.d, 1e-5f, "park d round-trip");
    CHECK_NEAR(dq2.q, dq.q, 1e-5f, "park q round-trip");

    /* Pure q-axis current must produce ia = -iq*sin(theta). */
    dq_t q_only = { 0.0f, 2.0f };
    alpha_beta_t abq = inverse_park_transform(q_only, sinf(theta),
                                              cosf(theta));
    CHECK_NEAR(abq.alpha, -2.0f * sinf(theta), 1e-5f, "q axis alpha");
    CHECK_NEAR(wrap_angle(4.0f), 4.0f - 6.2831853f, 1e-5f, "wrap");
    CHECK_NEAR(wrap_angle(-4.0f), -4.0f + 6.2831853f, 1e-5f, "wrap-");
}

static void test_pi_anti_windup(void)
{
    pi_controller_t pi;
    pi_init(&pi, 1.0f, 10.0f, -5.0f, 5.0f);
    /* Drive hard into saturation for 1 s of loop time. */
    float out = 0.0f;
    for (int i = 0; i < 1000; i++) {
        out = pi_step(&pi, 100.0f, 0.0f, 0.001f);
    }
    CHECK_NEAR(out, 5.0f, 1e-6f, "pi saturates at limit");
    /* Integrator must not have wound up: reversing the error should
       bring the output down immediately, not after a long unwind. */
    out = pi_step(&pi, 0.0f, 100.0f, 0.001f);
    CHECK(out < 0.0f, "pi recovers immediately after saturation");

    /* Steady state: integral action removes static error. */
    pi_init(&pi, 0.5f, 20.0f, -10.0f, 10.0f);
    float plant = 0.0f;
    for (int i = 0; i < 5000; i++) {
        float u = pi_step(&pi, 3.0f, plant, 0.001f);
        plant += (u - plant) * 0.02f;   /* first-order plant */
    }
    CHECK_NEAR(plant, 3.0f, 0.01f, "pi removes steady-state error");
}

static void test_svpwm(void)
{
    /* Sweep the full circle at several magnitudes: duties must stay
       in [0,1], sectors must advance monotonically, and the average
       duty (common mode aside) must track the commanded vector. */
    int prev_sector = 0;
    for (int deg = 0; deg < 360; deg += 3) {
        float a = (float)deg * 3.14159265f / 180.0f;
        float mag = 8.0f;    /* inside linear range (13.86 V) */
        svpwm_output_t o = svpwm_compute(mag * cosf(a),
                                         mag * sinf(a), 24.0f);
        CHECK(o.duty_a >= 0.0f && o.duty_a <= 1.0f, "duty a range");
        CHECK(o.duty_b >= 0.0f && o.duty_b <= 1.0f, "duty b range");
        CHECK(o.duty_c >= 0.0f && o.duty_c <= 1.0f, "duty c range");
        CHECK(o.sector >= 1 && o.sector <= 6, "sector range");
        CHECK(o.saturated == 0, "no saturation inside hexagon");
        if (prev_sector != 0) {
            int diff = (o.sector - prev_sector + 6) % 6;
            CHECK(diff == 0 || diff == 1, "sector advances in order");
        }
        prev_sector = o.sector;
        /* Reconstruct alpha voltage from duties: va - (va+vb+vc)/3
           scaled by Vdc must equal commanded v_alpha. */
        float va = o.duty_a * 24.0f, vb = o.duty_b * 24.0f,
              vc = o.duty_c * 24.0f;
        float v_alpha_rec = va - (va + vb + vc) / 3.0f;
        CHECK_NEAR(v_alpha_rec, mag * cosf(a), 0.05f,
                   "svpwm alpha reconstruction");
    }
    /* Zero vector -> all duties 0.5. */
    svpwm_output_t z = svpwm_compute(0.0f, 0.0f, 24.0f);
    CHECK_NEAR(z.duty_a, 0.5f, 1e-6f, "zero vector duty");
    /* Overmodulation: scaled back, duties still valid. */
    svpwm_output_t big = svpwm_compute(30.0f, 0.0f, 24.0f);
    CHECK(big.saturated == 1, "overmodulation flagged");
    CHECK(big.duty_a <= 1.0f && big.duty_b >= 0.0f,
          "overmodulation duties valid");
}

static fault_input_t healthy_input(void)
{
    fault_input_t in;
    memset(&in, 0, sizeof(in));
    in.ia = 2.0f; in.ib = -1.0f;
    in.temperature_c = 60.0f;
    in.iq_ref = 3.0f;
    in.speed_rpm = 1500.0f;
    in.vdc = 24.0f;
    in.encoder_alive = 1;
    in.drive_enabled = 1;
    return in;
}

static void test_faults(void)
{
    fault_manager_t fm;
    fault_manager_init(&fm);
    fault_input_t in = healthy_input();
    CHECK(fault_manager_step(&fm, &in, 0.001f) == FAULT_NONE,
          "healthy drive no fault");

    /* Overcurrent latches and cannot clear while present. */
    in.ia = 15.0f;
    uint32_t f = fault_manager_step(&fm, &in, 0.001f);
    CHECK(f & FAULT_OVERCURRENT, "overcurrent trips");
    CHECK(fault_manager_clear(&fm) == 0,
          "cannot clear active fault");
    in.ia = 0.0f; in.ib = 0.0f;
    f = fault_manager_step(&fm, &in, 0.001f);
    CHECK(f & FAULT_OVERCURRENT, "fault stays latched");
    CHECK(fault_manager_clear(&fm) == 1, "clear after condition gone");
    CHECK(fault_manager_step(&fm, &in, 0.001f) == FAULT_NONE,
          "fault cleared");

    /* Stall needs the full 500 ms; a brief start-up must not trip. */
    fault_manager_init(&fm);
    in = healthy_input();
    in.iq_ref = 7.0f; in.speed_rpm = 0.0f;
    for (int i = 0; i < 400; i++) {
        f = fault_manager_step(&fm, &in, 0.001f);
    }
    CHECK(!(f & FAULT_STALL), "no stall trip before timeout");
    for (int i = 0; i < 200; i++) {
        f = fault_manager_step(&fm, &in, 0.001f);
    }
    CHECK(f & FAULT_STALL, "stall trips after timeout");

    /* Encoder loss, bus voltage, temperature. */
    fault_manager_init(&fm);
    in = healthy_input();
    in.encoder_alive = 0;
    for (int i = 0; i < 250; i++) {
        f = fault_manager_step(&fm, &in, 0.001f);
    }
    CHECK(f & FAULT_ENCODER_LOSS, "encoder loss trips");

    fault_manager_init(&fm);
    in = healthy_input();
    in.vdc = 15.0f;
    CHECK(fault_manager_step(&fm, &in, 0.001f)
          & FAULT_BUS_UNDERVOLTAGE, "bus undervoltage trips");
    in.vdc = 33.0f;
    CHECK(fault_manager_step(&fm, &in, 0.001f)
          & FAULT_BUS_OVERVOLTAGE, "bus overvoltage trips");
    in.vdc = 24.0f; in.temperature_c = 110.0f;
    CHECK(fault_manager_step(&fm, &in, 0.001f)
          & FAULT_OVERTEMPERATURE, "overtemperature trips");
}

static void test_telemetry(void)
{
    /* CRC-16/CCITT check value for "123456789" is 0x29B1. */
    const char *s = "123456789";
    CHECK(crc16_ccitt((const uint8_t *)s, 9) == 0x29B1u,
          "crc16 check value");

    telemetry_state_t state = { 42, -1500, 3250, -12, 240, 63, 0x0005 };
    uint8_t frame[TELEMETRY_FRAME_SIZE];
    telemetry_pack_state(&state, frame);
    telemetry_state_t back;
    CHECK(telemetry_unpack_state(frame, &back) == 1, "frame unpacks");
    CHECK(back.sequence == 42 && back.speed_rpm == -1500 &&
          back.iq_ma == 3250 && back.id_ma == -12 &&
          back.vdc_deci_v == 240 && back.temperature_c == 63 &&
          back.fault_mask == 0x0005, "frame fields round-trip");

    frame[5] ^= 0xFFu;   /* corrupt one payload byte */
    CHECK(telemetry_unpack_state(frame, &back) == 0,
          "corrupted frame rejected");
}

static void test_foc_controller(void)
{
    foc_controller_t foc;
    foc_init(&foc);
    foc_input_t in;
    memset(&in, 0, sizeof(in));
    in.vdc = 24.0f;

    /* Disabled: zero vector out regardless of references. */
    foc_set_speed_ref(&foc, 1500.0f);
    foc_output_t out = foc_current_loop_step(&foc, &in, 50e-6f);
    CHECK_NEAR(out.pwm.duty_a, 0.5f, 1e-6f, "disabled zero vector");

    /* Enabled at standstill with a speed reference: iq reference
       saturates at the command limit, duties stay in range. */
    foc_set_enabled(&foc, 1);
    for (int i = 0; i < 100; i++) {
        foc_speed_loop_step(&foc, 0.0f, 0.001f);
    }
    CHECK_NEAR(foc.iq_ref, MOTOR_IQ_CMD_LIMIT_A, 1e-4f,
               "iq ref limited");
    for (int i = 0; i < 200; i++) {
        in.theta_elec = 0.01f * (float)i;
        out = foc_current_loop_step(&foc, &in, 50e-6f);
        CHECK(out.pwm.duty_a >= 0.0f && out.pwm.duty_a <= 1.0f,
              "foc duty range");
    }
    /* Speed reference clamp. */
    foc_set_speed_ref(&foc, 99999.0f);
    CHECK_NEAR(foc.speed_ref_rpm, MOTOR_MAX_SPEED_RPM, 1e-4f,
               "speed ref clamped");
}

int main(void)
{
    test_transforms();
    test_pi_anti_windup();
    test_svpwm();
    test_faults();
    test_telemetry();
    test_foc_controller();
    printf("%d checks, %d failures\n", checks, failures);
    if (failures == 0) printf("all firmware tests passed\n");
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
