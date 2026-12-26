#include "telemetry.h"
#include <string.h>

uint16_t crc16_ccitt(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000u)
                ? (uint16_t)((crc << 1) ^ 0x1021u)
                : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

size_t telemetry_pack_state(const telemetry_state_t *state,
                            uint8_t out[TELEMETRY_FRAME_SIZE])
{
    memset(out, 0, TELEMETRY_FRAME_SIZE);
    out[0] = TELEMETRY_SYNC;
    out[1] = TELEMETRY_TYPE_STATE;
    put_u16(&out[2], state->sequence);
    put_u16(&out[4], (uint16_t)state->speed_rpm);
    put_u16(&out[6], (uint16_t)state->iq_ma);
    put_u16(&out[8], (uint16_t)state->id_ma);
    out[10] = state->vdc_deci_v;
    out[11] = (uint8_t)state->temperature_c;
    put_u16(&out[12], state->fault_mask);
    put_u16(&out[14], crc16_ccitt(out, 14));
    return TELEMETRY_FRAME_SIZE;
}

int telemetry_unpack_state(const uint8_t in[TELEMETRY_FRAME_SIZE],
                           telemetry_state_t *state)
{
    if (in[0] != TELEMETRY_SYNC || in[1] != TELEMETRY_TYPE_STATE) {
        return 0;
    }
    if (get_u16(&in[14]) != crc16_ccitt(in, 14)) return 0;
    state->sequence = get_u16(&in[2]);
    state->speed_rpm = (int16_t)get_u16(&in[4]);
    state->iq_ma = (int16_t)get_u16(&in[6]);
    state->id_ma = (int16_t)get_u16(&in[8]);
    state->vdc_deci_v = in[10];
    state->temperature_c = (int8_t)in[11];
    state->fault_mask = get_u16(&in[12]);
    return 1;
}
