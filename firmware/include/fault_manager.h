/**
 * @file fault_manager.h
 * @brief Latched fault detection for the motor drive.
 *
 * Faults latch: once tripped, the drive stays disabled until the
 * fault condition has cleared AND fault_manager_clear() is called
 * explicitly (e.g. from a host command).  This prevents automatic
 * restart into a short circuit or a stalled rotor.
 *
 * Trip conditions (thresholds in fault_manager.c):
 *   overcurrent    |ia| or |ib| or |ic| above trip level
 *   overtemperature heatsink / winding NTC above limit
 *   stall          high iq with near-zero speed for > 500 ms
 *   encoder loss   no encoder counts while iq is commanded
 *   bus voltage    DC bus outside [DC_BUS_MIN_V, DC_BUS_MAX_V]
 */
#ifndef FAULT_MANAGER_H
#define FAULT_MANAGER_H

#include <stdint.h>

typedef enum {
    FAULT_NONE            = 0,
    FAULT_OVERCURRENT     = 1u << 0,
    FAULT_OVERTEMPERATURE = 1u << 1,
    FAULT_STALL           = 1u << 2,
    FAULT_ENCODER_LOSS    = 1u << 3,
    FAULT_BUS_UNDERVOLTAGE= 1u << 4,
    FAULT_BUS_OVERVOLTAGE = 1u << 5
} fault_code_t;

typedef struct {
    float ia;             /* phase currents [A]              */
    float ib;
    float temperature_c;  /* heatsink temperature [degC]     */
    float iq_ref;         /* commanded q current [A]         */
    float speed_rpm;      /* measured speed [rpm]            */
    float vdc;            /* DC-bus voltage [V]              */
    int   encoder_alive;  /* counts seen in last check window*/
    int   drive_enabled;
} fault_input_t;

typedef struct {
    uint32_t latched;       /* bitmask of latched faults       */
    uint32_t active;        /* bitmask of currently true faults*/
    float    stall_timer_s; /* accumulated stall time          */
    float    encoder_timer_s;
} fault_manager_t;

void fault_manager_init(fault_manager_t *fm);

/**
 * Evaluate fault conditions.  Call at 1 kHz (dt = 0.001).
 * Returns the latched fault bitmask; nonzero means the drive must
 * be disabled immediately (gate-driver enable pulled low).
 */
uint32_t fault_manager_step(fault_manager_t *fm,
                            const fault_input_t *in, float dt);

/**
 * Attempt to clear latched faults.  Succeeds (returns 1) only when
 * no fault condition is currently active.
 */
int fault_manager_clear(fault_manager_t *fm);

#endif /* FAULT_MANAGER_H */
