/* Copyright The odrive-can-driver Contributors */

/**
 * @file
 * @brief 对照固定固件的独立帧与字段检查 0.5.8 编解码和缓存。
 */

#include <odrive_can_driver/fw_v0_5_8.h>
#include "protocol_vectors.h"

static void fields(const vector_t *vector, odrive_can_v058_message_t *m, bool build)
{
    static const struct {
        const char *tag;
        odrive_can_v058_kind_t kind;
        unsigned count;
    } tags[] = {
        {"heartbeat", ODRIVE_CAN_V058_HEARTBEAT, 5},
        {"estop", ODRIVE_CAN_V058_ESTOP, 0},
        {"motor_error", ODRIVE_CAN_V058_MOTOR_ERROR, 2},
        {"encoder_error", ODRIVE_CAN_V058_ENCODER_ERROR, 1},
        {"sensorless_error", ODRIVE_CAN_V058_SENSORLESS_ERROR, 1},
        {"set_axis_node_id", ODRIVE_CAN_V058_SET_AXIS_NODE_ID, 1},
        {"set_axis_requested_state", ODRIVE_CAN_V058_SET_AXIS_REQUESTED_STATE, 1},
        {"encoder_estimates", ODRIVE_CAN_V058_ENCODER_ESTIMATES, 2},
        {"encoder_count", ODRIVE_CAN_V058_ENCODER_COUNT, 2},
        {"set_controller_modes", ODRIVE_CAN_V058_SET_CONTROLLER_MODES, 2},
        {"set_input_pos", ODRIVE_CAN_V058_SET_INPUT_POS, 3},
        {"set_input_vel", ODRIVE_CAN_V058_SET_INPUT_VEL, 2},
        {"set_input_torque", ODRIVE_CAN_V058_SET_INPUT_TORQUE, 1},
        {"set_limits", ODRIVE_CAN_V058_SET_LIMITS, 2},
        {"start_anticogging", ODRIVE_CAN_V058_START_ANTICOGGING, 0},
        {"set_traj_vel_limit", ODRIVE_CAN_V058_SET_TRAJ_VEL_LIMIT, 1},
        {"set_traj_accel_limits", ODRIVE_CAN_V058_SET_TRAJ_ACCEL_LIMITS, 2},
        {"set_traj_inertia", ODRIVE_CAN_V058_SET_TRAJ_INERTIA, 1},
        {"iq", ODRIVE_CAN_V058_IQ, 2},
        {"sensorless_estimates", ODRIVE_CAN_V058_SENSORLESS_ESTIMATES, 2},
        {"reboot", ODRIVE_CAN_V058_REBOOT, 0},
        {"bus_voltage_current", ODRIVE_CAN_V058_BUS_VOLTAGE_CURRENT, 2},
        {"clear_errors", ODRIVE_CAN_V058_CLEAR_ERRORS, 0},
        {"set_linear_count", ODRIVE_CAN_V058_SET_LINEAR_COUNT, 1},
        {"set_pos_gain", ODRIVE_CAN_V058_SET_POS_GAIN, 1},
        {"set_vel_gains", ODRIVE_CAN_V058_SET_VEL_GAINS, 2},
        {"adc_voltage", ODRIVE_CAN_V058_ADC_VOLTAGE, 1},
        {"controller_error", ODRIVE_CAN_V058_CONTROLLER_ERROR, 1},
        {"fault_snapshot", ODRIVE_CAN_V058_FAULT_SNAPSHOT, 5},
    };

    bool query = strncmp(vector->tag, "query_", 6) == 0;
    const char *tag = vector->tag + (query ? 6 : 0);
    size_t i = 0;
    while (i < sizeof tags / sizeof tags[0] && strcmp(tag, tags[i].tag) != 0) {
        ++i;
    }
    CHECK(vector, i < sizeof tags / sizeof tags[0]);
    odrive_can_v058_kind_t kind = tags[i].kind;
    if (query) {
        bool remote = vector->frame.kind == ODRIVE_CAN_FRAME_REMOTE;
        bool argument = kind == ODRIVE_CAN_V058_FAULT_SNAPSHOT || kind == ODRIVE_CAN_V058_ADC_VOLTAGE;
        CHECK(vector, vector->field_count == (size_t)argument);
        odrive_can_v058_kind_t request = remote ? ODRIVE_CAN_V058_REMOTE_REQUEST : ODRIVE_CAN_V058_REQUEST;
        if (build) {
            m->kind = request;
            m->value.request.reply = kind;
            m->value.request.dlc = vector->frame.dlc;
            m->value.request.argument = (uint8_t)vector->fields[0];
        } else {
            CHECK(vector, m->kind == request && m->value.request.reply == kind);
            CHECK(vector, !remote || m->value.request.dlc == vector->frame.dlc);
            CHECK(vector, !argument || m->value.request.argument == vector->fields[0]);
        }
        return;
    }
    CHECK(vector, vector->field_count == tags[i].count);
    if (build) {
        m->kind = kind;
    } else {
        CHECK(vector, m->kind == kind);
    }
#define FIELD(member, index) scalar_field(vector, &m->value.member, sizeof(m->value.member), index, build)
    switch (kind) {
    case ODRIVE_CAN_V058_HEARTBEAT:
        FIELD(heartbeat.axis_error, 0);
        FIELD(heartbeat.axis_state, 1);
        FIELD(heartbeat.motor_flags, 2);
        FIELD(heartbeat.encoder_flags, 3);
        FIELD(heartbeat.controller_flags, 4);
        break;
    case ODRIVE_CAN_V058_MOTOR_ERROR: {
        uint64_t word = vector->fields[0] | (uint64_t)vector->fields[1] << 32;
        if (build) {
            m->value.motor_error = word;
        } else {
            CHECK(vector, m->value.motor_error == word);
        }
        break;
    }
    case ODRIVE_CAN_V058_ENCODER_ERROR:
        FIELD(encoder_error, 0);
        break;
    case ODRIVE_CAN_V058_SENSORLESS_ERROR:
        FIELD(sensorless_error, 0);
        break;
    case ODRIVE_CAN_V058_SET_AXIS_NODE_ID:
        FIELD(node_id, 0);
        break;
    case ODRIVE_CAN_V058_SET_AXIS_REQUESTED_STATE:
        FIELD(requested_state, 0);
        break;
    case ODRIVE_CAN_V058_ENCODER_ESTIMATES:
        FIELD(encoder_estimates.position, 0);
        FIELD(encoder_estimates.velocity, 1);
        break;
    case ODRIVE_CAN_V058_ENCODER_COUNT:
        FIELD(encoder_count.shadow_count, 0);
        FIELD(encoder_count.count_in_cpr, 1);
        break;
    case ODRIVE_CAN_V058_SET_CONTROLLER_MODES:
        FIELD(controller_modes.control_mode, 0);
        FIELD(controller_modes.input_mode, 1);
        break;
    case ODRIVE_CAN_V058_SET_INPUT_POS:
        FIELD(set_input_pos.position, 0);
        FIELD(set_input_pos.velocity_ff, 1);
        FIELD(set_input_pos.torque_ff, 2);
        break;
    case ODRIVE_CAN_V058_SET_INPUT_VEL:
        FIELD(set_input_vel.velocity, 0);
        FIELD(set_input_vel.torque_ff, 1);
        break;
    case ODRIVE_CAN_V058_SET_INPUT_TORQUE:
        FIELD(torque, 0);
        break;
    case ODRIVE_CAN_V058_SET_LIMITS:
        FIELD(limits.velocity, 0);
        FIELD(limits.current, 1);
        break;
    case ODRIVE_CAN_V058_SET_TRAJ_VEL_LIMIT:
        FIELD(traj_vel_limit, 0);
        break;
    case ODRIVE_CAN_V058_SET_TRAJ_ACCEL_LIMITS:
        FIELD(traj_accel_limits.acceleration, 0);
        FIELD(traj_accel_limits.deceleration, 1);
        break;
    case ODRIVE_CAN_V058_SET_TRAJ_INERTIA:
        FIELD(traj_inertia, 0);
        break;
    case ODRIVE_CAN_V058_IQ:
        FIELD(iq.setpoint, 0);
        FIELD(iq.measured, 1);
        break;
    case ODRIVE_CAN_V058_SENSORLESS_ESTIMATES:
        FIELD(sensorless_estimates.position, 0);
        FIELD(sensorless_estimates.velocity, 1);
        break;
    case ODRIVE_CAN_V058_BUS_VOLTAGE_CURRENT:
        FIELD(bus.voltage, 0);
        FIELD(bus.current, 1);
        break;
    case ODRIVE_CAN_V058_SET_LINEAR_COUNT:
        FIELD(linear_count, 0);
        break;
    case ODRIVE_CAN_V058_SET_POS_GAIN:
        FIELD(pos_gain, 0);
        break;
    case ODRIVE_CAN_V058_SET_VEL_GAINS:
        FIELD(vel_gains.gain, 0);
        FIELD(vel_gains.integrator_gain, 1);
        break;
    case ODRIVE_CAN_V058_ADC_VOLTAGE:
        FIELD(adc_voltage, 0);
        break;
    case ODRIVE_CAN_V058_CONTROLLER_ERROR:
        FIELD(controller_error, 0);
        break;
    case ODRIVE_CAN_V058_FAULT_SNAPSHOT:
        FIELD(snapshot.page, 0);
        FIELD(snapshot.version, 1);
        FIELD(snapshot.valid, 2);
        FIELD(snapshot.axis_state, 3);
        FIELD(snapshot.word, 4);
        break;
    default:
        CHECK(vector, !vector->field_count);
    }
#undef FIELD
}

static void check_encode(const vector_t *vector)
{
    odrive_can_v058_message_t m = {0};
    fields(vector, &m, true);
    odrive_can_frame_t frame;
    memset(&frame, 0x5a, sizeof frame);
    uint8_t before[sizeof frame];
    memcpy(before, &frame, sizeof before);
    odrive_can_codec_error_t error;
    odrive_can_codec_status_t status = odrive_can_v058_encode(vector->node, &m, &frame, &error);
    CHECK(vector, status == error.status);
    if (strncmp(vector->mode, "reject_", 7) == 0) {
        CHECK(vector, memcmp(&frame, before, sizeof before) == 0);
        if (strcmp(vector->mode, "reject_invalid_node") == 0) {
            CHECK(vector, status == ODRIVE_CAN_CODEC_INVALID_NODE_ID && error.value == 64);
        } else if (strcmp(vector->mode, "reject_range") == 0) {
            CHECK(vector, status == ODRIVE_CAN_CODEC_INVALID_ARGUMENT);
        } else {
            CHECK(vector, status == ODRIVE_CAN_CODEC_NON_FINITE);
            CHECK(vector, error.field == expected_non_finite_field(vector));
        }
        return;
    }
    CHECK(vector, status == ODRIVE_CAN_CODEC_OK);
    CHECK(vector, frame.id == vector->frame.id && frame.kind == vector->frame.kind);
    CHECK(vector, frame.data_len == vector->frame.data_len && frame.dlc == vector->frame.dlc);
    CHECK(vector, memcmp(frame.data, vector->data, sizeof frame.data) == 0);
}

static void check_decode(const vector_t *vector)
{
    odrive_can_v058_message_t m;
    memset(&m, 0x5a, sizeof m);
    uint8_t before[sizeof m];
    memcpy(before, &m, sizeof m);
    odrive_can_codec_error_t error;
    odrive_can_codec_status_t status = odrive_can_v058_decode(vector->node, &vector->frame, &m, &error);
    CHECK(vector, status == error.status && status == expected_decode_status(vector->tag));
    if (status == ODRIVE_CAN_CODEC_OK) {
        fields(vector, &m, false);
    } else {
        CHECK(vector, memcmp(&m, before, sizeof before) == 0);
        check_decode_error(vector, status, &error);
    }
}

static void check_cache_and_invalid_inputs(void)
{
    const vector_t context = {0};
    const vector_t *v = &context;
    odrive_can_v058_cache_t cache = {0};
    odrive_can_v058_message_t m = {.kind = ODRIVE_CAN_V058_MOTOR_ERROR, .value.motor_error = UINT64_C(1) << 63};
    CHECK(v, !odrive_can_v058_cache_get(&cache, m.kind));
    CHECK(v, odrive_can_v058_cache_record(&cache, &m, 0));
    CHECK(v, odrive_can_v058_cache_get(&cache, m.kind)->response.value.motor_error == (UINT64_C(1) << 63));
    CHECK(v, odrive_can_v058_cache_record(&cache, &m, UINT64_MAX));
    m.value.motor_error = 0;
    CHECK(v, !odrive_can_v058_cache_record(&cache, &m, UINT64_MAX - 1));
    CHECK(v, odrive_can_v058_cache_get(&cache, m.kind)->response.value.motor_error != 0);
    CHECK(v, odrive_can_v058_cache_record(&cache, &m, UINT64_MAX));
    CHECK(v, odrive_can_v058_cache_get(&cache, m.kind)->response.value.motor_error == 0);
    m.kind = ODRIVE_CAN_V058_HEARTBEAT;
    CHECK(v, odrive_can_v058_cache_record(&cache, &m, 7));
    CHECK(v, odrive_can_v058_cache_get(&cache, m.kind)->received_at_us == 7);
    CHECK(v, odrive_can_v058_cache_get(&cache, ODRIVE_CAN_V058_MOTOR_ERROR)->received_at_us == UINT64_MAX);

    odrive_can_frame_t frame;
    m.kind = ODRIVE_CAN_V058_REMOTE_REQUEST;
    m.value.request.reply = ODRIVE_CAN_V058_FAULT_SNAPSHOT;
    CHECK(v, !odrive_can_v058_cache_record(&cache, &m, 8));
    CHECK(v, odrive_can_v058_encode(1, &m, &frame, NULL) == ODRIVE_CAN_CODEC_INVALID_FRAME_KIND);
    m.value.request.reply = ODRIVE_CAN_V058_ENCODER_ESTIMATES;
    m.value.request.dlc = 9;
    CHECK(v, odrive_can_v058_encode(1, &m, &frame, NULL) == ODRIVE_CAN_CODEC_INVALID_REMOTE_DLC);
    m.kind = ODRIVE_CAN_V058_REQUEST;
    m.value.request.reply = ODRIVE_CAN_V058_HEARTBEAT;
    CHECK(v, odrive_can_v058_encode(1, &m, &frame, NULL) == ODRIVE_CAN_CODEC_INVALID_ARGUMENT);
    m.kind = (odrive_can_v058_kind_t)0xff;
    CHECK(v, !odrive_can_v058_cache_record(&cache, &m, 9));
    CHECK(v, odrive_can_v058_encode(1, &m, &frame, NULL) == ODRIVE_CAN_CODEC_INVALID_ARGUMENT);
    odrive_can_frame_view_t input = {.id_kind = ODRIVE_CAN_ID_STANDARD, .id = 0x23,
                                     .kind = ODRIVE_CAN_FRAME_DATA, .data_len = 8};
    CHECK(v, odrive_can_v058_decode(1, &input, &m, NULL) == ODRIVE_CAN_CODEC_INVALID_ARGUMENT);
    CHECK(v, odrive_can_v058_decode(64, &input, &m, NULL) == ODRIVE_CAN_CODEC_INVALID_NODE_ID);
    input.data_len = 0;
    CHECK(v, odrive_can_v058_decode(1, &input, &m, NULL) == ODRIVE_CAN_CODEC_OK);
    CHECK(v, m.kind == ODRIVE_CAN_V058_REQUEST);
}

/** @brief 运行 0.5.8 固定向量与边界用例。 */
int main(int argc, char **argv)
{
    check_cache_and_invalid_inputs();
    return run_vectors(argc, argv, check_encode, check_decode);
}
