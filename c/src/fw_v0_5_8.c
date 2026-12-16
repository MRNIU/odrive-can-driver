/* Copyright The odrive-can-driver Contributors */

/**
 * @file
 * @brief ssXue MINI mks-fw-v0.5.8 的经典 CANSimple，按 can_simple.cpp 区分查询和回复。
 */

#include <odrive_can_driver/fw_v0_5_8.h>

#include "codec_internal.h"

/* 0 表示非回复。槽号与线上命令号无关，每个节点只保存本协议的十二类反馈。 */
static const uint8_t slots[] = {
    [ODRIVE_CAN_V058_HEARTBEAT] = 1,
    [ODRIVE_CAN_V058_MOTOR_ERROR] = 2,
    [ODRIVE_CAN_V058_ENCODER_ERROR] = 3,
    [ODRIVE_CAN_V058_SENSORLESS_ERROR] = 4,
    [ODRIVE_CAN_V058_ENCODER_ESTIMATES] = 5,
    [ODRIVE_CAN_V058_ENCODER_COUNT] = 6,
    [ODRIVE_CAN_V058_IQ] = 7,
    [ODRIVE_CAN_V058_SENSORLESS_ESTIMATES] = 8,
    [ODRIVE_CAN_V058_BUS_VOLTAGE_CURRENT] = 9,
    [ODRIVE_CAN_V058_ADC_VOLTAGE] = 10,
    [ODRIVE_CAN_V058_CONTROLLER_ERROR] = 11,
    [ODRIVE_CAN_V058_FAULT_SNAPSHOT] = 12,
};

static unsigned response_slot(odrive_can_v058_kind_t kind)
{
    return (unsigned)kind < sizeof slots ? slots[kind] : 0;
}

const odrive_can_v058_cached_response_t *odrive_can_v058_cache_get(
    const odrive_can_v058_cache_t *cache, odrive_can_v058_kind_t kind)
{
    unsigned slot = response_slot(kind);
    if (cache == NULL || slot == 0 || cache->entries[slot - 1].response.kind != kind) {
        return NULL;
    }
    return &cache->entries[slot - 1];
}

bool odrive_can_v058_cache_record(
    odrive_can_v058_cache_t *cache, const odrive_can_v058_message_t *response, uint64_t received_at_us)
{
    unsigned slot = response ? response_slot(response->kind) : 0;
    if (cache == NULL || slot == 0) {
        return false;
    }
    odrive_can_v058_cached_response_t *entry = &cache->entries[slot - 1];
    if (received_at_us < entry->received_at_us) {
        return false;
    }
    entry->response = *response;
    entry->received_at_us = received_at_us;
    return true;
}

static bool queryable(odrive_can_v058_kind_t kind)
{
    return kind != ODRIVE_CAN_V058_HEARTBEAT && response_slot(kind) != 0;
}

static bool needs_argument(odrive_can_v058_kind_t kind)
{
    return kind == ODRIVE_CAN_V058_ADC_VOLTAGE || kind == ODRIVE_CAN_V058_FAULT_SNAPSHOT;
}

/* 规范编码使用最短命令长度。回复始终是 8 字节，即使只定义了前四字节。 */
static uint8_t data_length(odrive_can_v058_kind_t kind)
{
    switch (kind) {
    case ODRIVE_CAN_V058_ESTOP:
    case ODRIVE_CAN_V058_START_ANTICOGGING:
    case ODRIVE_CAN_V058_REBOOT:
    case ODRIVE_CAN_V058_CLEAR_ERRORS:
        return 0;
    case ODRIVE_CAN_V058_SET_AXIS_NODE_ID:
    case ODRIVE_CAN_V058_SET_AXIS_REQUESTED_STATE:
    case ODRIVE_CAN_V058_SET_INPUT_TORQUE:
    case ODRIVE_CAN_V058_SET_TRAJ_VEL_LIMIT:
    case ODRIVE_CAN_V058_SET_TRAJ_INERTIA:
    case ODRIVE_CAN_V058_SET_LINEAR_COUNT:
    case ODRIVE_CAN_V058_SET_POS_GAIN:
        return 4;
    default:
        return 8;
    }
}

static odrive_can_codec_status_t remote_status(odrive_can_v058_kind_t kind, uint8_t dlc,
                                               odrive_can_codec_error_t *error)
{
    if (dlc > CLASSIC_CAN_MAX_LENGTH) {
        if (error) {
            error->value = dlc;
        }
        return ODRIVE_CAN_CODEC_INVALID_REMOTE_DLC;
    }
    if (!queryable(kind) || needs_argument(kind)) {
        if (error) {
            error->command_id = (uint8_t)kind;
        }
        return ODRIVE_CAN_CODEC_INVALID_FRAME_KIND;
    }
    return ODRIVE_CAN_CODEC_OK;
}

static odrive_can_codec_status_t put_pair(
    uint8_t *data, const float *first, odrive_can_float_field_t first_field,
    const float *second, odrive_can_float_field_t second_field, odrive_can_codec_error_t *error)
{
    odrive_can_codec_status_t status = put_command_f32(data, first, first_field, error);
    return status == ODRIVE_CAN_CODEC_OK ? put_command_f32(data + 4, second, second_field, error) : status;
}

static odrive_can_codec_status_t encode_payload(
    const odrive_can_v058_message_t *m, uint8_t *data, odrive_can_codec_error_t *error)
{
    switch (m->kind) {
    case ODRIVE_CAN_V058_HEARTBEAT:
        put_u32(data, m->value.heartbeat.axis_error);
        data[4] = m->value.heartbeat.axis_state;
        data[5] = m->value.heartbeat.motor_flags;
        data[6] = m->value.heartbeat.encoder_flags;
        data[7] = m->value.heartbeat.controller_flags;
        break;
    case ODRIVE_CAN_V058_MOTOR_ERROR:
        put_u32(data, (uint32_t)m->value.motor_error);
        put_u32(data + 4, (uint32_t)(m->value.motor_error >> 32));
        break;
    case ODRIVE_CAN_V058_ENCODER_ERROR:
        put_u32(data, m->value.encoder_error);
        break;
    case ODRIVE_CAN_V058_SENSORLESS_ERROR:
        put_u32(data, m->value.sensorless_error);
        break;
    case ODRIVE_CAN_V058_SET_AXIS_NODE_ID:
        if (m->value.node_id > MAX_NODE_ID) {
            return invalid_node_id(m->value.node_id, error);
        }
        put_u32(data, m->value.node_id);
        break;
    case ODRIVE_CAN_V058_SET_AXIS_REQUESTED_STATE:
        put_u32(data, m->value.requested_state);
        break;
    case ODRIVE_CAN_V058_ENCODER_ESTIMATES:
        put_f32(data, &m->value.encoder_estimates.position);
        put_f32(data + 4, &m->value.encoder_estimates.velocity);
        break;
    case ODRIVE_CAN_V058_ENCODER_COUNT:
        put_u32(data, (uint32_t)m->value.encoder_count.shadow_count);
        put_u32(data + 4, (uint32_t)m->value.encoder_count.count_in_cpr);
        break;
    case ODRIVE_CAN_V058_SET_CONTROLLER_MODES:
        put_u32(data, (uint32_t)m->value.controller_modes.control_mode);
        put_u32(data + 4, (uint32_t)m->value.controller_modes.input_mode);
        break;
    case ODRIVE_CAN_V058_SET_INPUT_POS:
        put_u16(data + 4, (uint16_t)m->value.set_input_pos.velocity_ff);
        put_u16(data + 6, (uint16_t)m->value.set_input_pos.torque_ff);
        return put_command_f32(data, &m->value.set_input_pos.position, ODRIVE_CAN_FLOAT_FIELD_POSITION, error);
    case ODRIVE_CAN_V058_SET_INPUT_VEL:
        return put_pair(data, &m->value.set_input_vel.velocity, ODRIVE_CAN_FLOAT_FIELD_VELOCITY,
                        &m->value.set_input_vel.torque_ff, ODRIVE_CAN_FLOAT_FIELD_TORQUE_FF, error);
    case ODRIVE_CAN_V058_SET_INPUT_TORQUE:
        return put_command_f32(data, &m->value.torque, ODRIVE_CAN_FLOAT_FIELD_TORQUE, error);
    case ODRIVE_CAN_V058_SET_LIMITS: {
        odrive_can_codec_status_t status = put_pair(
            data, &m->value.limits.velocity, ODRIVE_CAN_FLOAT_FIELD_VELOCITY,
            &m->value.limits.current, ODRIVE_CAN_FLOAT_FIELD_CURRENT, error);
        if (status != ODRIVE_CAN_CODEC_OK) {
            return status;
        }
        if (m->value.limits.velocity < 0 || m->value.limits.current < 0) {
            return ODRIVE_CAN_CODEC_INVALID_ARGUMENT;
        }
        break;
    }
    case ODRIVE_CAN_V058_SET_TRAJ_VEL_LIMIT:
        return put_command_f32(data, &m->value.traj_vel_limit, ODRIVE_CAN_FLOAT_FIELD_VELOCITY, error);
    case ODRIVE_CAN_V058_SET_TRAJ_ACCEL_LIMITS:
        return put_pair(data, &m->value.traj_accel_limits.acceleration, ODRIVE_CAN_FLOAT_FIELD_ACCELERATION,
                        &m->value.traj_accel_limits.deceleration, ODRIVE_CAN_FLOAT_FIELD_DECELERATION, error);
    case ODRIVE_CAN_V058_SET_TRAJ_INERTIA:
        return put_command_f32(data, &m->value.traj_inertia, ODRIVE_CAN_FLOAT_FIELD_INERTIA, error);
    case ODRIVE_CAN_V058_IQ:
        put_f32(data, &m->value.iq.setpoint);
        put_f32(data + 4, &m->value.iq.measured);
        break;
    case ODRIVE_CAN_V058_SENSORLESS_ESTIMATES:
        put_f32(data, &m->value.sensorless_estimates.position);
        put_f32(data + 4, &m->value.sensorless_estimates.velocity);
        break;
    case ODRIVE_CAN_V058_BUS_VOLTAGE_CURRENT:
        put_f32(data, &m->value.bus.voltage);
        put_f32(data + 4, &m->value.bus.current);
        break;
    case ODRIVE_CAN_V058_SET_LINEAR_COUNT:
        put_u32(data, (uint32_t)m->value.linear_count);
        break;
    case ODRIVE_CAN_V058_SET_POS_GAIN:
        return put_command_f32(data, &m->value.pos_gain, ODRIVE_CAN_FLOAT_FIELD_GAIN, error);
    case ODRIVE_CAN_V058_SET_VEL_GAINS:
        return put_pair(data, &m->value.vel_gains.gain, ODRIVE_CAN_FLOAT_FIELD_GAIN,
                        &m->value.vel_gains.integrator_gain, ODRIVE_CAN_FLOAT_FIELD_INTEGRATOR_GAIN, error);
    case ODRIVE_CAN_V058_ADC_VOLTAGE:
        put_f32(data, &m->value.adc_voltage);
        break;
    case ODRIVE_CAN_V058_CONTROLLER_ERROR:
        put_u32(data, m->value.controller_error);
        break;
    case ODRIVE_CAN_V058_FAULT_SNAPSHOT:
        data[0] = m->value.snapshot.page;
        data[1] = m->value.snapshot.version;
        data[2] = m->value.snapshot.valid;
        data[3] = m->value.snapshot.axis_state;
        put_u32(data + 4, m->value.snapshot.word);
        break;
    case ODRIVE_CAN_V058_ESTOP:
    case ODRIVE_CAN_V058_START_ANTICOGGING:
    case ODRIVE_CAN_V058_REBOOT:
    case ODRIVE_CAN_V058_CLEAR_ERRORS:
        break;
    default:
        return ODRIVE_CAN_CODEC_INVALID_ARGUMENT;
    }
    return ODRIVE_CAN_CODEC_OK;
}

static odrive_can_codec_status_t encode(
    uint32_t node_id, const odrive_can_v058_message_t *m, odrive_can_frame_t *out,
    odrive_can_codec_error_t *error)
{
    if (m == NULL || out == NULL) {
        return ODRIVE_CAN_CODEC_INVALID_ARGUMENT;
    }
    if (node_id > MAX_NODE_ID) {
        return invalid_node_id(node_id, error);
    }
    odrive_can_frame_t frame = {.kind = ODRIVE_CAN_FRAME_DATA};
    odrive_can_v058_kind_t kind = m->kind;
    if (kind == ODRIVE_CAN_V058_REQUEST || kind == ODRIVE_CAN_V058_REMOTE_REQUEST) {
        kind = m->value.request.reply;
        if (!queryable(kind)) {
            return ODRIVE_CAN_CODEC_INVALID_ARGUMENT;
        }
        if (m->kind == ODRIVE_CAN_V058_REMOTE_REQUEST) {
            frame.kind = ODRIVE_CAN_FRAME_REMOTE;
            frame.dlc = m->value.request.dlc;
            odrive_can_codec_status_t status = remote_status(kind, frame.dlc, error);
            if (status != ODRIVE_CAN_CODEC_OK) {
                return status;
            }
        } else if (needs_argument(kind)) {
            if (kind == ODRIVE_CAN_V058_FAULT_SNAPSHOT && m->value.request.argument > 13) {
                return ODRIVE_CAN_CODEC_INVALID_ARGUMENT;
            }
            frame.data_len = frame.dlc = 1;
            frame.data[0] = m->value.request.argument;
        }
    } else {
        odrive_can_codec_status_t status = encode_payload(m, frame.data, error);
        if (status != ODRIVE_CAN_CODEC_OK) {
            return status;
        }
        frame.data_len = frame.dlc = data_length(kind);
    }
    frame.id = (uint16_t)((node_id << NODE_SHIFT) | (unsigned)kind);
    *out = frame;
    return ODRIVE_CAN_CODEC_OK;
}

odrive_can_codec_status_t odrive_can_v058_encode(
    uint32_t node_id, const odrive_can_v058_message_t *message, odrive_can_frame_t *frame,
    odrive_can_codec_error_t *error)
{
    if (error != NULL) {
        *error = (odrive_can_codec_error_t){0};
    }
    odrive_can_codec_status_t status = encode(node_id, message, frame, error);
    if (error != NULL) {
        error->status = status;
    }
    return status;
}

static odrive_can_codec_status_t decode_payload(
    const uint8_t *data, odrive_can_v058_message_t *m, odrive_can_codec_error_t *error)
{
    switch (m->kind) {
    case ODRIVE_CAN_V058_HEARTBEAT:
        m->value.heartbeat.axis_error = get_u32(data);
        m->value.heartbeat.axis_state = data[4];
        m->value.heartbeat.motor_flags = data[5];
        m->value.heartbeat.encoder_flags = data[6];
        m->value.heartbeat.controller_flags = data[7];
        break;
    case ODRIVE_CAN_V058_MOTOR_ERROR:
        m->value.motor_error = (uint64_t)get_u32(data) | (uint64_t)get_u32(data + 4) << 32;
        break;
    case ODRIVE_CAN_V058_ENCODER_ERROR:
        m->value.encoder_error = get_u32(data);
        break;
    case ODRIVE_CAN_V058_SENSORLESS_ERROR:
        m->value.sensorless_error = get_u32(data);
        break;
    case ODRIVE_CAN_V058_SET_AXIS_NODE_ID:
        m->value.node_id = get_u32(data);
        if (m->value.node_id > MAX_NODE_ID) {
            return invalid_node_id(m->value.node_id, error);
        }
        break;
    case ODRIVE_CAN_V058_SET_AXIS_REQUESTED_STATE:
        m->value.requested_state = get_u32(data);
        break;
    case ODRIVE_CAN_V058_ENCODER_ESTIMATES:
        get_f32(&m->value.encoder_estimates.position, data);
        get_f32(&m->value.encoder_estimates.velocity, data + 4);
        break;
    case ODRIVE_CAN_V058_ENCODER_COUNT:
        m->value.encoder_count.shadow_count = get_i32(data);
        m->value.encoder_count.count_in_cpr = get_i32(data + 4);
        break;
    case ODRIVE_CAN_V058_SET_CONTROLLER_MODES:
        m->value.controller_modes.control_mode = get_i32(data);
        m->value.controller_modes.input_mode = get_i32(data + 4);
        break;
    case ODRIVE_CAN_V058_SET_INPUT_POS:
        get_f32(&m->value.set_input_pos.position, data);
        m->value.set_input_pos.velocity_ff = get_i16(data + 4);
        m->value.set_input_pos.torque_ff = get_i16(data + 6);
        break;
    case ODRIVE_CAN_V058_SET_INPUT_VEL:
        get_f32(&m->value.set_input_vel.velocity, data);
        get_f32(&m->value.set_input_vel.torque_ff, data + 4);
        break;
    case ODRIVE_CAN_V058_SET_INPUT_TORQUE:
        get_f32(&m->value.torque, data);
        break;
    case ODRIVE_CAN_V058_SET_LIMITS:
        get_f32(&m->value.limits.velocity, data);
        get_f32(&m->value.limits.current, data + 4);
        break;
    case ODRIVE_CAN_V058_SET_TRAJ_VEL_LIMIT:
        get_f32(&m->value.traj_vel_limit, data);
        break;
    case ODRIVE_CAN_V058_SET_TRAJ_ACCEL_LIMITS:
        get_f32(&m->value.traj_accel_limits.acceleration, data);
        get_f32(&m->value.traj_accel_limits.deceleration, data + 4);
        break;
    case ODRIVE_CAN_V058_SET_TRAJ_INERTIA:
        get_f32(&m->value.traj_inertia, data);
        break;
    case ODRIVE_CAN_V058_IQ:
        get_f32(&m->value.iq.setpoint, data);
        get_f32(&m->value.iq.measured, data + 4);
        break;
    case ODRIVE_CAN_V058_SENSORLESS_ESTIMATES:
        get_f32(&m->value.sensorless_estimates.position, data);
        get_f32(&m->value.sensorless_estimates.velocity, data + 4);
        break;
    case ODRIVE_CAN_V058_BUS_VOLTAGE_CURRENT:
        get_f32(&m->value.bus.voltage, data);
        get_f32(&m->value.bus.current, data + 4);
        break;
    case ODRIVE_CAN_V058_SET_LINEAR_COUNT:
        m->value.linear_count = get_i32(data);
        break;
    case ODRIVE_CAN_V058_SET_POS_GAIN:
        get_f32(&m->value.pos_gain, data);
        break;
    case ODRIVE_CAN_V058_SET_VEL_GAINS:
        get_f32(&m->value.vel_gains.gain, data);
        get_f32(&m->value.vel_gains.integrator_gain, data + 4);
        break;
    case ODRIVE_CAN_V058_ADC_VOLTAGE:
        get_f32(&m->value.adc_voltage, data);
        break;
    case ODRIVE_CAN_V058_CONTROLLER_ERROR:
        m->value.controller_error = get_u32(data);
        break;
    case ODRIVE_CAN_V058_FAULT_SNAPSHOT:
        m->value.snapshot.page = data[0];
        m->value.snapshot.version = data[1];
        m->value.snapshot.valid = data[2];
        m->value.snapshot.axis_state = data[3];
        m->value.snapshot.word = get_u32(data + 4);
        break;
    default:
        /* 无参数命令的类型已经由 ID 给出。 */
        break;
    }
    return ODRIVE_CAN_CODEC_OK;
}

static odrive_can_codec_status_t decode(
    uint32_t node_id, const odrive_can_frame_view_t *frame, odrive_can_v058_message_t *out,
    odrive_can_codec_error_t *error)
{
    if (frame == NULL || out == NULL) {
        return ODRIVE_CAN_CODEC_INVALID_ARGUMENT;
    }
    if (node_id > MAX_NODE_ID) {
        return invalid_node_id(node_id, error);
    }
    if (frame->id_kind == ODRIVE_CAN_ID_EXTENDED) {
        return ODRIVE_CAN_CODEC_UNSUPPORTED_EXTENDED_ID;
    }
    if (frame->id_kind != ODRIVE_CAN_ID_STANDARD) {
        return ODRIVE_CAN_CODEC_INVALID_ARGUMENT;
    }
    if (frame->id > MAX_STANDARD_ID) {
        if (error != NULL) {
            error->value = frame->id;
        }
        return ODRIVE_CAN_CODEC_INVALID_STANDARD_ID;
    }
    unsigned wire = frame->id & COMMAND_MASK;
    if ((frame->id >> NODE_SHIFT) != node_id || wire == 0 || wire > ODRIVE_CAN_V058_FAULT_SNAPSHOT) {
        return ODRIVE_CAN_CODEC_UNRELATED;
    }
    if (wire == 0x08) {
        if (error != NULL) {
            error->command_id = wire;
        }
        return ODRIVE_CAN_CODEC_UNSUPPORTED_COMMAND;
    }
    odrive_can_v058_kind_t kind = (odrive_can_v058_kind_t)wire;
    if (frame->kind == ODRIVE_CAN_FRAME_FD) {
        return ODRIVE_CAN_CODEC_UNSUPPORTED_CAN_FD;
    }
    if (frame->kind == ODRIVE_CAN_FRAME_REMOTE) {
        odrive_can_codec_status_t status = remote_status(kind, frame->dlc, error);
        if (status == ODRIVE_CAN_CODEC_OK) {
            *out = (odrive_can_v058_message_t){
                .kind = ODRIVE_CAN_V058_REMOTE_REQUEST,
                .value.request = {.reply = kind, .dlc = frame->dlc},
            };
        }
        return status;
    }
    if (frame->kind != ODRIVE_CAN_FRAME_DATA || (frame->data_len != 0 && frame->data == NULL)) {
        return ODRIVE_CAN_CODEC_INVALID_ARGUMENT;
    }
    size_t len = frame->data_len;
    if (queryable(kind) && len == (needs_argument(kind) ? 1U : 0U)) {
        *out = (odrive_can_v058_message_t){
            .kind = ODRIVE_CAN_V058_REQUEST,
            .value.request = {.reply = kind, .argument = len ? frame->data[0] : 0},
        };
        return ODRIVE_CAN_CODEC_OK;
    }
    uint8_t expected = data_length(kind);
    /* can_has_data_payload 允许这两个 4 字节命令带尾部填充。 */
    bool padded = len == 8 && (kind == ODRIVE_CAN_V058_SET_AXIS_REQUESTED_STATE ||
                              kind == ODRIVE_CAN_V058_SET_INPUT_TORQUE);
    if (len != expected && !padded) {
        if (error != NULL) {
            error->command_id = wire;
            error->expected_length = expected;
            error->actual_length = len;
        }
        return ODRIVE_CAN_CODEC_INVALID_LENGTH;
    }
    odrive_can_v058_message_t m = {.kind = kind};
    odrive_can_codec_status_t status = decode_payload(frame->data, &m, error);
    if (status == ODRIVE_CAN_CODEC_OK) {
        *out = m;
    }
    return status;
}

odrive_can_codec_status_t odrive_can_v058_decode(
    uint32_t node_id, const odrive_can_frame_view_t *frame, odrive_can_v058_message_t *message,
    odrive_can_codec_error_t *error)
{
    if (error != NULL) {
        *error = (odrive_can_codec_error_t){0};
    }
    odrive_can_codec_status_t status = decode(node_id, frame, message, error);
    if (error != NULL) {
        error->status = status;
    }
    return status;
}
