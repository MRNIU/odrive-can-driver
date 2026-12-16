/* Copyright The odrive-can-protocol Contributors */
/* Copyright The odrive-can-driver Contributors */

/**
 * @file
 * @brief 内部使用的节点范围、整数与浮点小端转换，两个固件版本共用。
 */

#ifndef ODRIVE_CAN_DRIVER_CODEC_INTERNAL_H
#define ODRIVE_CAN_DRIVER_CODEC_INTERNAL_H

#include <odrive_can_driver/frame.h>

#include <float.h>
#include <limits.h>
#include <stdbool.h>
#include <string.h>

_Static_assert(CHAR_BIT == 8, "CANSimple requires 8-bit bytes");
_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 && FLT_MIN_EXP == -125 && FLT_MAX_EXP == 128,
               "CANSimple requires IEEE 754 binary32 float");

enum {
    NODE_SHIFT = 5,
    COMMAND_MASK = 0x1f,
    MAX_NODE_ID = 63,
    MAX_STANDARD_ID = 0x07ff,
    CLASSIC_CAN_MAX_LENGTH = 8,
};

static inline void put_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static inline void put_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static inline uint32_t get_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static inline int32_t get_i32(const uint8_t *data)
{
    uint32_t bits = get_u32(data);
    if (bits <= INT32_MAX) {
        return (int32_t)bits;
    }
    return -1 - (int32_t)(UINT32_MAX - bits);
}

static inline int16_t get_i16(const uint8_t *data)
{
    uint16_t bits = (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
    if (bits <= INT16_MAX) {
        return (int16_t)bits;
    }
    return (int16_t)(-1 - (int16_t)(UINT16_MAX - bits));
}

static inline void get_f32(float *value, const uint8_t *data)
{
    uint32_t bits = get_u32(data);
    memcpy(value, &bits, sizeof bits);
}

static inline uint32_t f32_bits(const float *value)
{
    uint32_t bits;
    memcpy(&bits, value, sizeof bits);
    return bits;
}

static inline void put_f32(uint8_t *data, const float *value)
{
    put_u32(data, f32_bits(value));
}

static inline odrive_can_codec_status_t put_command_f32(
    uint8_t *data,
    const float *value,
    odrive_can_float_field_t field,
    odrive_can_codec_error_t *error)
{
    uint32_t bits = f32_bits(value);
    if ((bits & UINT32_C(0x7f800000)) == UINT32_C(0x7f800000)) {
        if (error != NULL) {
            error->field = field;
        }
        return ODRIVE_CAN_CODEC_NON_FINITE;
    }
    put_u32(data, bits);
    return ODRIVE_CAN_CODEC_OK;
}

static inline odrive_can_codec_status_t invalid_node_id(uint32_t node_id, odrive_can_codec_error_t *error)
{
    if (error != NULL) {
        error->value = node_id;
    }
    return ODRIVE_CAN_CODEC_INVALID_NODE_ID;
}

#endif
