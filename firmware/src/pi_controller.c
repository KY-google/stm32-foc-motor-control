#include "pi_controller.h"
#include "foc_math.h" /* clampf */
#include <math.h>

void pi_init(pi_controller_t *pi, float kp, float ki,
             float out_min, float out_max)
{
    pi->kp = kp;
    pi->ki = ki;
    pi->integral = 0.0f;
    pi->out_min = out_min;
    pi->out_max = out_max;
    /* Bound the integrator so ki*integral alone cannot exceed the
       output range by more than the proportional headroom. */
    pi->integral_max = (ki > 0.0f)
        ? (out_max - out_min) / ki
        : 0.0f;
}

void pi_reset(pi_controller_t *pi)
{
    pi->integral = 0.0f;
}

float pi_step(pi_controller_t *pi, float reference, float feedback,
              float dt)
{
    float error = reference - feedback;
    float p_term = pi->kp * error;
    float unsaturated = p_term + pi->ki * pi->integral;
    float output = clampf(unsaturated, pi->out_min, pi->out_max);

    /* Conditional integration: integrate unless saturated in the same
       direction as the error. */
    int saturated_high = (unsaturated >= pi->out_max) && (error > 0.0f);
    int saturated_low  = (unsaturated <= pi->out_min) && (error < 0.0f);
    if (!saturated_high && !saturated_low && dt > 0.0f) {
        pi->integral += error * dt;
        if (pi->integral_max > 0.0f) {
            pi->integral = clampf(pi->integral,
                                  -pi->integral_max, pi->integral_max);
        }
        unsaturated = p_term + pi->ki * pi->integral;
        output = clampf(unsaturated, pi->out_min, pi->out_max);
    }
    return output;
}
