/**
 * @file telemetry.h
 * @brief Telemetry / command frames for CAN or UART transport.
 *
 * Frame layout (little-endian, fixed 16 bytes for classic CAN
 * two-frame or UART streaming):
 *   [0]    sync 0xA5
 *   [1]    message type (0x01 telemetry, 0x02 command)
 *   [2..3] sequence counter
 *   [4..5] speed [rpm]            int16
 *   [6..7] iq current [mA]        int16
 *   [8..9] id current [mA]        int16
 *   [10]   DC-bus voltage [0.1 V] uint8
 *   [11]   heatsink temp [degC]   int8
 *   [12..13] fault bitmask        uint16
 *   [14..15] CRC-16/CCITT over bytes [0..13]
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include <stddef.h>

#define TELEMETRY_FRAME_SIZE 16
#define TELEMETRY_SYNC       0xA5u
#define TELEMETRY_TYPE_STATE 0x01u
#define TELEMETRY_TYPE_CMD   0x02u

typedef struct {
    uint16_t sequence;
    int16_t  speed_rpm;
    int16_t  iq_ma;
    int16_t  id_ma;
    uint8_t  vdc_deci_v;
    int8_t   temperature_c;
    uint16_t fault_mask;
} telemetry_state_t;

/** CRC-16/CCITT (poly 0x1021, init 0xFFFF), bitwise reference. */
uint16_t crc16_ccitt(const uint8_t *data, size_t length);

/** Pack a state frame; returns TELEMETRY_FRAME_SIZE. */
size_t telemetry_pack_state(const telemetry_state_t *state,
                            uint8_t out[TELEMETRY_FRAME_SIZE]);

/** Unpack and verify a state frame; returns 1 on success. */
int telemetry_unpack_state(const uint8_t in[TELEMETRY_FRAME_SIZE],
                           telemetry_state_t *state);

#endif /* TELEMETRY_H */
