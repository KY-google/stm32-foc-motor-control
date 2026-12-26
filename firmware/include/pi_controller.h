/**
 * @file pi_controller.h
 * @brief PI controller with clamping anti-windup and output limiting.
 *
 * Form: u = kp*e + ki * integral(e dt).  Anti-windup uses conditional
 * integration: the integrator is frozen while the output is saturated
 * and the error would drive it deeper into saturation.  This keeps
 * recovery from current/voltage limiting fast and overshoot-free,
 * which matters when the speed loop commands iq into its limit
 * during large speed steps.
 */
#ifndef PI_CONTROLLER_H
#define PI_CONTROLLER_H

typedef struct {
    float kp;            /* proportional gain                      */
    float ki;            /* integral gain [1/s]                    */
    float integral;      /* integrator state (pre-ki)              */
    float out_min;       /* output lower limit                     */
    float out_max;       /* output upper limit                     */
    float integral_max;  /* integrator clamp (0 = derive from out) */
} pi_controller_t;

/** Initialise a PI controller; integrator starts at zero. */
void pi_init(pi_controller_t *pi, float kp, float ki,
             float out_min, float out_max);

/** Reset the integrator (e.g. on enable / fault clear). */
void pi_reset(pi_controller_t *pi);

/** Run one PI step. dt is the loop period in seconds. */
float pi_step(pi_controller_t *pi, float reference, float feedback,
              float dt);

#endif /* PI_CONTROLLER_H */
