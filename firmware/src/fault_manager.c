#include "fault_manager.h"
#include "motor_params.h"
#include <math.h>

#define OVERCURRENT_TRIP_A   (MOTOR_MAX_CURRENT_A * 1.5f) /* 12 A pk */
#define OVERTEMP_TRIP_C      95.0f
#define STALL_IQ_A           (MOTOR_RATED_CURRENT_A * 0.9f)
#define STALL_SPEED_RPM      30.0f
#define STALL_TIME_S         0.5f
#define ENCODER_LOSS_TIME_S  0.2f
#define ENCODER_MIN_IQ_A     1.0f

void fault_manager_init(fault_manager_t *fm)
{
    fm->latched = FAULT_NONE;
    fm->active = FAULT_NONE;
    fm->stall_timer_s = 0.0f;
    fm->encoder_timer_s = 0.0f;
}

uint32_t fault_manager_step(fault_manager_t *fm,
                            const fault_input_t *in, float dt)
{
    uint32_t active = FAULT_NONE;
    float ic = -in->ia - in->ib;

    if (fabsf(in->ia) > OVERCURRENT_TRIP_A ||
        fabsf(in->ib) > OVERCURRENT_TRIP_A ||
        fabsf(ic)     > OVERCURRENT_TRIP_A) {
        active |= FAULT_OVERCURRENT;
    }
    if (in->temperature_c > OVERTEMP_TRIP_C) {
        active |= FAULT_OVERTEMPERATURE;
    }
    if (in->vdc < DC_BUS_MIN_V) active |= FAULT_BUS_UNDERVOLTAGE;
    if (in->vdc > DC_BUS_MAX_V) active |= FAULT_BUS_OVERVOLTAGE;

    /* Stall: torque is being produced but the rotor is not moving.
       Timed so normal start-up acceleration does not trip. */
    if (in->drive_enabled &&
        fabsf(in->iq_ref) > STALL_IQ_A &&
        fabsf(in->speed_rpm) < STALL_SPEED_RPM) {
        fm->stall_timer_s += dt;
        if (fm->stall_timer_s >= STALL_TIME_S) active |= FAULT_STALL;
    } else {
        fm->stall_timer_s = 0.0f;
    }

    /* Encoder loss: current is commanded but no counts arrive.
       Without position feedback FOC must stop, not guess. */
    if (in->drive_enabled &&
        fabsf(in->iq_ref) > ENCODER_MIN_IQ_A &&
        !in->encoder_alive) {
        fm->encoder_timer_s += dt;
        if (fm->encoder_timer_s >= ENCODER_LOSS_TIME_S) {
            active |= FAULT_ENCODER_LOSS;
        }
    } else {
        fm->encoder_timer_s = 0.0f;
    }

    fm->active = active;
    fm->latched |= active;
    return fm->latched;
}

int fault_manager_clear(fault_manager_t *fm)
{
    if (fm->active != FAULT_NONE) return 0;
    fm->latched = FAULT_NONE;
    fm->stall_timer_s = 0.0f;
    fm->encoder_timer_s = 0.0f;
    return 1;
}
