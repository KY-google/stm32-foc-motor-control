#include "foc_controller.h"
#include "foc_math.h"
#include "motor_params.h"
#include <math.h>

#define CURRENT_LOOP_BW_RAD_S  (2.0f * 3.14159265f * 800.0f)
#define SPEED_LOOP_BW_RAD_S    (2.0f * 3.14159265f * 30.0f)
#define RPM_TO_RAD_S           0.104719755f

void foc_init(foc_controller_t *foc)
{
    float kp_i = MOTOR_LD_H * CURRENT_LOOP_BW_RAD_S;
    float ki_i = MOTOR_RS_OHM * CURRENT_LOOP_BW_RAD_S;
    pi_init(&foc->pi_d, kp_i, ki_i, -VOLTAGE_LIMIT_V, VOLTAGE_LIMIT_V);
    pi_init(&foc->pi_q, kp_i, ki_i, -VOLTAGE_LIMIT_V, VOLTAGE_LIMIT_V);

    float kp_s = MOTOR_INERTIA_KGM2 * SPEED_LOOP_BW_RAD_S
               / MOTOR_KT_NM_PER_A;
    float ki_s = kp_s * SPEED_LOOP_BW_RAD_S * 0.25f;
    pi_init(&foc->pi_speed, kp_s, ki_s,
            -MOTOR_IQ_CMD_LIMIT_A, MOTOR_IQ_CMD_LIMIT_A);

    foc->iq_ref = 0.0f;
    foc->id_ref = 0.0f;
    foc->speed_ref_rpm = 0.0f;
    foc->enabled = 0;
}

void foc_set_enabled(foc_controller_t *foc, int enabled)
{
    foc->enabled = enabled;
    if (!enabled) {
        pi_reset(&foc->pi_d);
        pi_reset(&foc->pi_q);
        pi_reset(&foc->pi_speed);
        foc->iq_ref = 0.0f;
    }
}

void foc_set_speed_ref(foc_controller_t *foc, float rpm)
{
    foc->speed_ref_rpm = clampf(rpm, -MOTOR_MAX_SPEED_RPM,
                                MOTOR_MAX_SPEED_RPM);
}

void foc_speed_loop_step(foc_controller_t *foc, float speed_rpm,
                         float dt)
{
    if (!foc->enabled) {
        foc->iq_ref = 0.0f;
        return;
    }
    foc->iq_ref = pi_step(&foc->pi_speed,
                          foc->speed_ref_rpm * RPM_TO_RAD_S,
                          speed_rpm * RPM_TO_RAD_S, dt);
}

foc_output_t foc_current_loop_step(foc_controller_t *foc,
                                   const foc_input_t *in, float dt)
{
    foc_output_t out;
    float sin_t = sinf(in->theta_elec);
    float cos_t = cosf(in->theta_elec);

    alpha_beta_t i_ab = clarke_transform(in->ia, in->ib);
    dq_t i_dq = park_transform(i_ab, sin_t, cos_t);
    out.id = i_dq.d;
    out.iq = i_dq.q;

    if (!foc->enabled) {
        out.vd = 0.0f;
        out.vq = 0.0f;
        out.pwm = svpwm_compute(0.0f, 0.0f, in->vdc);
        return out;
    }

    /* Decoupling feedforward + back-EMF compensation. */
    float vd_ff = -in->omega_elec * MOTOR_LQ_H * i_dq.q;
    float vq_ff =  in->omega_elec * (MOTOR_LD_H * i_dq.d
                                     + MOTOR_FLUX_WB);

    float vd = pi_step(&foc->pi_d, foc->id_ref, i_dq.d, dt) + vd_ff;
    float vq = pi_step(&foc->pi_q, foc->iq_ref, i_dq.q, dt) + vq_ff;

    /* Voltage vector limiting along its own direction; the PI
       anti-windup sees the per-axis limits, SVPWM rescales the
       vector if the combined magnitude still exceeds the hexagon. */
    float v_mag = sqrtf(vd * vd + vq * vq);
    float v_lim = in->vdc * 0.577350269f;
    if (v_mag > v_lim && v_mag > 0.0f) {
        vd *= v_lim / v_mag;
        vq *= v_lim / v_mag;
    }
    out.vd = vd;
    out.vq = vq;

    dq_t v_dq = { vd, vq };
    alpha_beta_t v_ab = inverse_park_transform(v_dq, sin_t, cos_t);
    out.pwm = svpwm_compute(v_ab.alpha, v_ab.beta, in->vdc);
    return out;
}
