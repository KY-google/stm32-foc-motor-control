/**
 * @file motor_params.h
 * @brief PMSM and power-stage parameters for the FOC controller.
 *
 * The values below describe the reference motor used by the host
 * simulation and by the default firmware build.  When porting to a
 * different motor, measure Rs / Ld / Lq / flux linkage (see
 * docs/tuning_guide.md) and update this header only; every gain in
 * the controller is derived from these constants.
 */
#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H

/* --- Motor (surface-mounted PMSM, reference unit) ------------------ */
#define MOTOR_POLE_PAIRS        4        /* pole pairs p               */
#define MOTOR_RS_OHM            0.35f    /* stator resistance [ohm]    */
#define MOTOR_LD_H              0.00045f /* d-axis inductance [H]      */
#define MOTOR_LQ_H              0.00045f /* q-axis inductance [H]      */
#define MOTOR_FLUX_WB           0.0085f  /* PM flux linkage [Wb]       */
#define MOTOR_INERTIA_KGM2      0.00025f /* rotor + load inertia       */
#define MOTOR_FRICTION_NMS      0.00010f /* viscous friction [N*m*s]   */
#define MOTOR_RATED_CURRENT_A   6.0f     /* rated phase current pk [A] */
#define MOTOR_MAX_CURRENT_A     8.0f     /* controller current limit   */
#define MOTOR_MAX_SPEED_RPM     3000.0f  /* application speed limit    */
#define MOTOR_IQ_CMD_LIMIT_A    7.5f     /* speed-loop iq command cap;
                                            headroom below the 8 A
                                            hardware limit absorbs
                                            current-loop overshoot     */

/* Torque constant for id = 0 control: Te = 1.5 * p * psi * iq.       */
#define MOTOR_KT_NM_PER_A \
    (1.5f * (float)MOTOR_POLE_PAIRS * MOTOR_FLUX_WB)

/* --- Power stage ---------------------------------------------------- */
#define DC_BUS_VOLTAGE_V        24.0f    /* nominal DC bus [V]         */
#define DC_BUS_MIN_V            18.0f    /* undervoltage trip [V]      */
#define DC_BUS_MAX_V            30.0f    /* overvoltage trip [V]       */
#define PWM_FREQUENCY_HZ        20000.0f /* TIM1 centre-aligned PWM    */
#define CURRENT_LOOP_HZ         20000.0f /* FOC current loop rate      */
#define SPEED_LOOP_HZ           1000.0f  /* speed loop rate            */
#define DEAD_TIME_NS            500      /* gate-driver dead time [ns] */

/* Linear SVPWM phase-voltage peak limit: Vdc / sqrt(3).              */
#define VOLTAGE_LIMIT_V         (DC_BUS_VOLTAGE_V * 0.577350269f)

/* --- Current sensing ------------------------------------------------ */
#define SHUNT_RESISTANCE_OHM    0.002f   /* 2 mOhm phase shunts        */
#define CURRENT_AMP_GAIN        20.0f    /* INA240-class amplifier     */
#define ADC_REFERENCE_V         3.3f
#define ADC_FULL_SCALE          4095.0f  /* 12-bit ADC                 */
/* Amps per ADC count: Vref / (4096 * Rshunt * gain).                  */
#define CURRENT_A_PER_COUNT \
    (ADC_REFERENCE_V / (4096.0f * SHUNT_RESISTANCE_OHM * CURRENT_AMP_GAIN))

/* --- Encoder -------------------------------------------------------- */
#define ENCODER_LINES           1024     /* incremental encoder PPR    */
#define ENCODER_COUNTS_PER_REV  (ENCODER_LINES * 4) /* quadrature x4   */

#endif /* MOTOR_PARAMS_H */
