/**
 * @file foc_controller.h
 * @brief Cascaded FOC controller: speed loop -> iq reference ->
 *        d/q current loops -> SVPWM duty cycles.
 *
 * Control strategy for the surface-mounted PMSM: id reference is
 * zero (maximum torque per ampere for Ld == Lq), iq is commanded by
 * the speed PI.  Cross-coupling feedforward terms
 *   vd_ff = -omega_e * Lq * iq
 *   vq_ff =  omega_e * (Ld * id + psi)
 * decouple the two current axes so each PI sees a first-order plant.
 *
 * The current loop runs at PWM rate (20 kHz) inside the ADC injected
 * conversion ISR; the speed loop runs at 1 kHz from a timer/RTOS
 * task.  This module is hardware independent: the application layer
 * supplies measured currents, rotor angle and bus voltage, and
 * applies the returned duty cycles to TIM1 compare registers.
 */
#ifndef FOC_CONTROLLER_H
#define FOC_CONTROLLER_H

#include "pi_controller.h"
#include "svpwm.h"

typedef struct {
    pi_controller_t pi_d;      /* d-axis current PI [V/A]        */
    pi_controller_t pi_q;      /* q-axis current PI [V/A]        */
    pi_controller_t pi_speed;  /* speed PI [A per rad/s]         */
    float iq_ref;              /* q-axis current reference [A]   */
    float id_ref;              /* d-axis current reference [A]   */
    float speed_ref_rpm;       /* commanded speed [rpm]          */
    int   enabled;             /* output stage enable            */
} foc_controller_t;

typedef struct {
    float ia;            /* measured phase A current [A]         */
    float ib;            /* measured phase B current [A]         */
    float theta_elec;    /* electrical rotor angle [rad]         */
    float omega_elec;    /* electrical angular speed [rad/s]     */
    float vdc;           /* measured DC-bus voltage [V]          */
} foc_input_t;

typedef struct {
    svpwm_output_t pwm;  /* duty cycles + sector + saturation    */
    float id;            /* measured d-axis current [A]          */
    float iq;            /* measured q-axis current [A]          */
    float vd;            /* commanded d-axis voltage [V]         */
    float vq;            /* commanded q-axis voltage [V]         */
} foc_output_t;

/**
 * Initialise with gains derived from motor_params.h:
 *   current loop bandwidth 800 Hz  -> kp = L*w, ki = Rs*w
 *   speed loop bandwidth ~25 Hz    -> kp = J*w/kt, ki = kp*w/4
 * See docs/tuning_guide.md for the derivation.
 */
void foc_init(foc_controller_t *foc);

/** Enable/disable the output stage; disabling resets integrators. */
void foc_set_enabled(foc_controller_t *foc, int enabled);

/** Set the speed reference (clamped to the application limit). */
void foc_set_speed_ref(foc_controller_t *foc, float rpm);

/**
 * Speed loop step (1 kHz): updates iq_ref from measured mechanical
 * speed in rpm.  Call foc_current_loop_step() at PWM rate.
 */
void foc_speed_loop_step(foc_controller_t *foc, float speed_rpm,
                         float dt);

/** Current loop step (20 kHz): one full FOC iteration. */
foc_output_t foc_current_loop_step(foc_controller_t *foc,
                                   const foc_input_t *in, float dt);

#endif /* FOC_CONTROLLER_H */
