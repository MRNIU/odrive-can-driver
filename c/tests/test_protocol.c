/* Copyright The odrive-can-driver Contributors */

/**
 * @file
 * @brief 用与 Rust 共用的独立向量验证 C 版 CANSimple 编解码器。
 */

#include "odrive_can_driver/fw_v0_5_1.h"
#include "protocol_vectors.h"

/** 测试向量中的消息名与 API 标签之间的映射。 */
typedef struct {
    const char *tag;                     /**< 测试向量中的消息名。 */
    odrive_can_message_kind_t direction; /**< 区分命令、查询和回复。 */
    int kind;                            /**< 对应方向下的消息枚举值。 */
    size_t field_count;                  /**< 消息字段数量。 */
} tag_t;

/**
 * @def COMMAND(name, symbol, count)
 * @brief 构造写命令的消息标签映射。
 * @param[in] name 测试向量的写命令名称标记。
 * @param[in] symbol 命令枚举值的后缀。
 * @param[in] count 写命令的消息字段数量。
 */
/**
 * @def QUERY(name, symbol)
 * @brief 构造 RTR 查询的消息标签映射。查询不含有效载荷字段。
 * @param[in] name 测试向量去掉 query_ 前缀后的查询名称标记。
 * @param[in] symbol 查询枚举值的后缀。
 */
/**
 * @def RESPONSE(name, symbol, count)
 * @brief 构造设备回复的消息标签映射。
 * @param[in] name 测试向量的回复名称标记。
 * @param[in] symbol 回复枚举值的后缀。
 * @param[in] count 回复的消息字段数量。
 */

/** 按测试向量的消息名查找 API 对应的消息标签。 */
static tag_t message_tag(const vector_t *vector)
{
#define COMMAND(name, symbol, count) { #name, ODRIVE_CAN_MESSAGE_COMMAND, ODRIVE_CAN_COMMAND_##symbol, count }
#define QUERY(name, symbol) { "query_" #name, ODRIVE_CAN_MESSAGE_REQUEST, ODRIVE_CAN_QUERY_##symbol, 0 }
#define RESPONSE(name, symbol, count) { #name, ODRIVE_CAN_MESSAGE_RESPONSE, ODRIVE_CAN_RESPONSE_##symbol, count }
    static const tag_t tags[] = {
        COMMAND(estop, ESTOP, 0),
        COMMAND(set_axis_node_id, SET_AXIS_NODE_ID, 1),
        COMMAND(set_axis_requested_state, SET_AXIS_REQUESTED_STATE, 1),
        COMMAND(set_controller_modes, SET_CONTROLLER_MODES, 2),
        COMMAND(set_input_pos, SET_INPUT_POS, 3),
        COMMAND(set_input_vel, SET_INPUT_VEL, 2),
        COMMAND(set_input_torque, SET_INPUT_TORQUE, 1),
        COMMAND(set_velocity_limit, SET_VELOCITY_LIMIT, 1),
        COMMAND(start_anticogging, START_ANTICOGGING, 0),
        COMMAND(set_traj_vel_limit, SET_TRAJ_VEL_LIMIT, 1),
        COMMAND(set_traj_accel_limits, SET_TRAJ_ACCEL_LIMITS, 2),
        COMMAND(set_traj_inertia, SET_TRAJ_INERTIA, 1),
        COMMAND(reboot, REBOOT, 0),
        COMMAND(clear_errors, CLEAR_ERRORS, 0),
        QUERY(motor_error, MOTOR_ERROR),
        QUERY(encoder_error, ENCODER_ERROR),
        QUERY(sensorless_error, SENSORLESS_ERROR),
        QUERY(encoder_estimates, ENCODER_ESTIMATES),
        QUERY(encoder_count, ENCODER_COUNT),
        QUERY(iq, IQ),
        QUERY(sensorless_estimates, SENSORLESS_ESTIMATES),
        QUERY(vbus_voltage, VBUS_VOLTAGE),
        RESPONSE(heartbeat, HEARTBEAT, 2),
        RESPONSE(motor_error, MOTOR_ERROR, 1),
        RESPONSE(encoder_error, ENCODER_ERROR, 1),
        RESPONSE(sensorless_error, SENSORLESS_ERROR, 1),
        RESPONSE(encoder_estimates, ENCODER_ESTIMATES, 2),
        RESPONSE(encoder_count, ENCODER_COUNT, 2),
        RESPONSE(iq, IQ, 2),
        RESPONSE(sensorless_estimates, SENSORLESS_ESTIMATES, 2),
        RESPONSE(vbus_voltage, VBUS_VOLTAGE, 1),
    };
#undef COMMAND
#undef QUERY
#undef RESPONSE
    for (size_t i = 0; i < sizeof(tags) / sizeof(tags[0]); ++i) {
        if (strcmp(vector->tag, tags[i].tag) == 0) {
            CHECK(vector, vector->field_count == tags[i].field_count);
            return tags[i];
        }
    }
    fprintf(stderr, "protocol vector line %zu: unknown message %s\n", vector->line, vector->tag);
    exit(EXIT_FAILURE);
}

/**
 * @def FIELD(member, index)
 * @brief 依据当前用例模式写入或比较对应字段。
 * @param[in,out] member API 消息字段。
 * @param[in] index 测试向量中的字段下标。
 */

/** 构造 API 输入消息，或逐字段核对实际解码结果。 */
static void message_fields(const vector_t *vector, odrive_can_message_t *message, bool build)
{
    tag_t tag = message_tag(vector);
    if (build) {
        message->kind = tag.direction;
    } else {
        CHECK(vector, message->kind == tag.direction);
    }

#define FIELD(member, index) scalar_field(vector, &(member), sizeof(member), index, build)
    if (tag.direction == ODRIVE_CAN_MESSAGE_COMMAND) {
        odrive_can_command_t *command = &message->value.command;
        if (build) {
            command->kind = (odrive_can_command_kind_t)tag.kind;
        } else {
            CHECK(vector, command->kind == (odrive_can_command_kind_t)tag.kind);
        }
        switch (command->kind) {
        case ODRIVE_CAN_COMMAND_SET_AXIS_NODE_ID:
            FIELD(command->value.set_axis_node_id.node_id, 0);
            break;
        case ODRIVE_CAN_COMMAND_SET_AXIS_REQUESTED_STATE:
            FIELD(command->value.set_axis_requested_state.state, 0);
            break;
        case ODRIVE_CAN_COMMAND_SET_CONTROLLER_MODES:
            FIELD(command->value.set_controller_modes.control_mode, 0);
            FIELD(command->value.set_controller_modes.input_mode, 1);
            break;
        case ODRIVE_CAN_COMMAND_SET_INPUT_POS:
            FIELD(command->value.set_input_pos.position, 0);
            FIELD(command->value.set_input_pos.velocity_ff, 1);
            FIELD(command->value.set_input_pos.torque_ff, 2);
            break;
        case ODRIVE_CAN_COMMAND_SET_INPUT_VEL:
            FIELD(command->value.set_input_vel.velocity, 0);
            FIELD(command->value.set_input_vel.torque_ff, 1);
            break;
        case ODRIVE_CAN_COMMAND_SET_INPUT_TORQUE:
            FIELD(command->value.set_input_torque.torque, 0);
            break;
        case ODRIVE_CAN_COMMAND_SET_VELOCITY_LIMIT:
            FIELD(command->value.set_velocity_limit.velocity, 0);
            break;
        case ODRIVE_CAN_COMMAND_SET_TRAJ_VEL_LIMIT:
            FIELD(command->value.set_traj_vel_limit.velocity, 0);
            break;
        case ODRIVE_CAN_COMMAND_SET_TRAJ_ACCEL_LIMITS:
            FIELD(command->value.set_traj_accel_limits.acceleration, 0);
            FIELD(command->value.set_traj_accel_limits.deceleration, 1);
            break;
        case ODRIVE_CAN_COMMAND_SET_TRAJ_INERTIA:
            FIELD(command->value.set_traj_inertia.inertia, 0);
            break;
        case ODRIVE_CAN_COMMAND_ESTOP:
        case ODRIVE_CAN_COMMAND_START_ANTICOGGING:
        case ODRIVE_CAN_COMMAND_REBOOT:
        case ODRIVE_CAN_COMMAND_CLEAR_ERRORS:
            break;
        }
    } else if (tag.direction == ODRIVE_CAN_MESSAGE_REQUEST) {
        if (build) {
            message->value.query = (odrive_can_query_t)tag.kind;
        } else {
            CHECK(vector, message->value.query == (odrive_can_query_t)tag.kind);
        }
    } else {
        odrive_can_response_t *response = &message->value.response;
        if (build) {
            response->kind = (odrive_can_response_kind_t)tag.kind;
        } else {
            CHECK(vector, response->kind == (odrive_can_response_kind_t)tag.kind);
        }
        switch (response->kind) {
        case ODRIVE_CAN_RESPONSE_HEARTBEAT:
            FIELD(response->value.heartbeat.axis_error, 0);
            FIELD(response->value.heartbeat.axis_state, 1);
            break;
        case ODRIVE_CAN_RESPONSE_MOTOR_ERROR:
            FIELD(response->value.motor_error, 0);
            break;
        case ODRIVE_CAN_RESPONSE_ENCODER_ERROR:
            FIELD(response->value.encoder_error, 0);
            break;
        case ODRIVE_CAN_RESPONSE_SENSORLESS_ERROR:
            FIELD(response->value.sensorless_error, 0);
            break;
        case ODRIVE_CAN_RESPONSE_ENCODER_ESTIMATES:
            FIELD(response->value.encoder_estimates.position, 0);
            FIELD(response->value.encoder_estimates.velocity, 1);
            break;
        case ODRIVE_CAN_RESPONSE_ENCODER_COUNT:
            FIELD(response->value.encoder_count.shadow_count, 0);
            FIELD(response->value.encoder_count.count_in_cpr, 1);
            break;
        case ODRIVE_CAN_RESPONSE_IQ:
            FIELD(response->value.iq.setpoint, 0);
            FIELD(response->value.iq.measured, 1);
            break;
        case ODRIVE_CAN_RESPONSE_SENSORLESS_ESTIMATES:
            FIELD(response->value.sensorless_estimates.position, 0);
            FIELD(response->value.sensorless_estimates.velocity, 1);
            break;
        case ODRIVE_CAN_RESPONSE_VBUS_VOLTAGE:
            FIELD(response->value.vbus_voltage, 0);
            break;
        }
    }
#undef FIELD
}

/** 检查编码拒绝的原因，或校验成功编码的帧及其完整数据缓冲区。 */
static void check_encode(const vector_t *vector)
{
    odrive_can_message_t message = {0};
    odrive_can_frame_t frame;
    odrive_can_codec_error_t error;
    memset(&frame, 0xa5, sizeof(frame));
    uint8_t before[sizeof(frame)];
    memcpy(before, &frame, sizeof(frame));
    message_fields(vector, &message, true);
    odrive_can_codec_status_t status = odrive_can_v051_encode(vector->node, &message, &frame, &error);
    CHECK(vector, error.status == status);
    if (status != ODRIVE_CAN_CODEC_OK) {
        CHECK(vector, memcmp(&frame, before, sizeof(frame)) == 0);
    }

    if (strcmp(vector->mode, "reject_invalid_node") == 0) {
        CHECK(vector, status == ODRIVE_CAN_CODEC_INVALID_NODE_ID);
        CHECK(vector, error.value == vector->node);
        return;
    }
    if (strncmp(vector->mode, "reject_", 7) == 0) {
        CHECK(vector, status == ODRIVE_CAN_CODEC_NON_FINITE);
        CHECK(vector, error.field == expected_non_finite_field(vector));
        return;
    }

    CHECK(vector, status == ODRIVE_CAN_CODEC_OK);
    CHECK(vector, frame.id == vector->frame.id);
    CHECK(vector, frame.kind == vector->frame.kind);
    CHECK(vector, frame.dlc == vector->frame.dlc);
    CHECK(vector, frame.data_len == vector->frame.data_len);
    CHECK(vector, memcmp(frame.data, vector->data, sizeof(frame.data)) == 0);
    odrive_can_frame_view_t view = odrive_can_v051_frame_view(&frame);
    CHECK(vector, view.id_kind == ODRIVE_CAN_ID_STANDARD);
    CHECK(vector, view.id == frame.id && view.kind == frame.kind);
    CHECK(vector, view.dlc == frame.dlc && view.data_len == frame.data_len);
    if (view.data_len != 0) {
        CHECK(vector, view.data == frame.data);
    }
}

/** 将固定线上字节交给解码器，校验消息内容或具体失败原因。 */
static void check_decode(const vector_t *vector)
{
    odrive_can_message_t message;
    odrive_can_codec_error_t error;
    memset(&message, 0xa5, sizeof(message));
    uint8_t before[sizeof(message)];
    memcpy(before, &message, sizeof(message));
    odrive_can_codec_status_t expected = expected_decode_status(vector->tag);
    CHECK(vector, expected == ODRIVE_CAN_CODEC_OK || strcmp(vector->mode, "decode") == 0);
    odrive_can_codec_status_t actual = odrive_can_v051_decode(vector->node, &vector->frame, &message, &error);
    CHECK(vector, actual == expected);
    CHECK(vector, error.status == expected);
    if (actual == ODRIVE_CAN_CODEC_OK) {
        message_fields(vector, &message, false);
        if (vector->frame.kind == ODRIVE_CAN_FRAME_REMOTE) {
            odrive_can_frame_view_t input = vector->frame;
            for (uint8_t dlc = 0; dlc <= 8; ++dlc) {
                input.dlc = dlc;
                CHECK(vector, odrive_can_v051_decode(vector->node, &input, &message, NULL) == ODRIVE_CAN_CODEC_OK);
                message_fields(vector, &message, false);
            }
        }
    } else {
        CHECK(vector, memcmp(&message, before, sizeof(message)) == 0);
        check_decode_error(vector, expected, &error);
    }
}

/** @brief 运行 0.5.1 协议向量。 */
int main(int argc, char **argv)
{
    return run_vectors(argc, argv, check_encode, check_decode);
}
