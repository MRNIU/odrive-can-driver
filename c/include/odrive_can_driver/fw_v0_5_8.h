/* Copyright The odrive-can-driver Contributors */

/**
 * @file
 * @brief ssXue MKS ODrive MINI mks-fw-v0.5.8 双向协议，依据固件提交 64972784。
 *
 * 仅编解码 11 位标准经典 CAN，使用小端整数和 IEEE 754 binary32。
 * 不选择设备、收发帧或决定控制策略。单槽 Driver 仍使用 0.5.1。
 */

#ifndef ODRIVE_CAN_DRIVER_FW_V0_5_8_H
#define ODRIVE_CAN_DRIVER_FW_V0_5_8_H

#include <stdbool.h>
#include <odrive_can_driver/frame.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 命令与回复以线上命令号标识，查询由两个独立标签表示，不能把空数据帧当作零值回复。 */
typedef enum {
    ODRIVE_CAN_V058_HEARTBEAT = 0x01,           /**< 轴状态和子系统标志。 */
    ODRIVE_CAN_V058_ESTOP = 0x02,               /**< 急停。 */
    ODRIVE_CAN_V058_MOTOR_ERROR = 0x03,         /**< 64 位电机错误。 */
    ODRIVE_CAN_V058_ENCODER_ERROR = 0x04,       /**< 编码器错误。 */
    ODRIVE_CAN_V058_SENSORLESS_ERROR = 0x05,    /**< 无感估计器错误。 */
    ODRIVE_CAN_V058_SET_AXIS_NODE_ID = 0x06,    /**< 设置节点号。 */
    ODRIVE_CAN_V058_SET_AXIS_REQUESTED_STATE = 0x07, /**< 请求轴状态。 */
    ODRIVE_CAN_V058_ENCODER_ESTIMATES = 0x09,   /**< 位置、速度估计。 */
    ODRIVE_CAN_V058_ENCODER_COUNT = 0x0a,       /**< 编码器计数。 */
    ODRIVE_CAN_V058_SET_CONTROLLER_MODES = 0x0b, /**< 设置控制模式与输入模式。 */
    ODRIVE_CAN_V058_SET_INPUT_POS = 0x0c,       /**< 设置位置与前馈。 */
    ODRIVE_CAN_V058_SET_INPUT_VEL = 0x0d,       /**< 设置速度与转矩前馈。 */
    ODRIVE_CAN_V058_SET_INPUT_TORQUE = 0x0e,    /**< 设置转矩。 */
    ODRIVE_CAN_V058_SET_LIMITS = 0x0f,          /**< 同时设置速度和电流上限。 */
    ODRIVE_CAN_V058_START_ANTICOGGING = 0x10,   /**< 启动抗齿槽标定。 */
    ODRIVE_CAN_V058_SET_TRAJ_VEL_LIMIT = 0x11,  /**< 设置轨迹速度限制。 */
    ODRIVE_CAN_V058_SET_TRAJ_ACCEL_LIMITS = 0x12, /**< 设置轨迹加减速限制。 */
    ODRIVE_CAN_V058_SET_TRAJ_INERTIA = 0x13,    /**< 设置轨迹惯量。 */
    ODRIVE_CAN_V058_IQ = 0x14,                  /**< q 轴电流。 */
    ODRIVE_CAN_V058_SENSORLESS_ESTIMATES = 0x15, /**< 无感估计值。 */
    ODRIVE_CAN_V058_REBOOT = 0x16,              /**< 请求复位。 */
    ODRIVE_CAN_V058_BUS_VOLTAGE_CURRENT = 0x17, /**< 母线电压、电流。 */
    ODRIVE_CAN_V058_CLEAR_ERRORS = 0x18,        /**< 请求清错。 */
    ODRIVE_CAN_V058_SET_LINEAR_COUNT = 0x19,    /**< 设置编码器线性计数。 */
    ODRIVE_CAN_V058_SET_POS_GAIN = 0x1a,        /**< 设置位置增益。 */
    ODRIVE_CAN_V058_SET_VEL_GAINS = 0x1b,       /**< 设置速度增益和积分增益。 */
    ODRIVE_CAN_V058_ADC_VOLTAGE = 0x1c,         /**< ADC 电压。 */
    ODRIVE_CAN_V058_CONTROLLER_ERROR = 0x1d,    /**< 控制器错误。 */
    ODRIVE_CAN_V058_FAULT_SNAPSHOT = 0x1e,      /**< 故障快照单页。 */
    ODRIVE_CAN_V058_REQUEST = 0x20,             /**< 数据帧查询，使用 request 成员。 */
    ODRIVE_CAN_V058_REMOTE_REQUEST,             /**< 经典 RTR 查询，使用 request 成员。 */
} odrive_can_v058_kind_t;

/** 固件定义的状态与心跳标志。 */
enum {
    ODRIVE_CAN_V058_AXIS_IDLE = 1,               /**< 空闲。 */
    ODRIVE_CAN_V058_AXIS_CLOSED_LOOP = 8,        /**< 闭环。 */
    ODRIVE_CAN_V058_CONTROLLER_ERROR_FLAG = 0x01, /**< controller_flags 的控制器错误位。 */
    ODRIVE_CAN_V058_TRAJECTORY_DONE = 0x80,      /**< controller_flags 的轨迹完成位。 */
};

/** 一条解码消息或待编码消息。无参数命令无需设置 value。 */
typedef struct {
    odrive_can_v058_kind_t kind; /**< 决定联合体的有效成员。 */
    union {
        struct {
            odrive_can_v058_kind_t reply; /**< 期望的回复类型，心跳不可查询。 */
            uint8_t argument; /**< 数据帧查询 ADC 的 GPIO 或快照页号 0 至 13，其他查询不使用。 */
            uint8_t dlc; /**< 仅 RTR 查询使用，取值 0 至 8。 */
        } request; /**< 主机查询。 */
        struct {
            uint32_t axis_error; /**< 轴错误位图。 */
            uint8_t axis_state; /**< 当前状态原始值。 */
            uint8_t motor_flags; /**< 电机标志原字节。 */
            uint8_t encoder_flags; /**< 编码器标志原字节。 */
            uint8_t controller_flags; /**< 控制器标志原字节，含轨迹完成位。 */
        } heartbeat; /**< 心跳。 */
        uint64_t motor_error; /**< 完整电机错误位图。 */
        uint32_t encoder_error; /**< 编码器错误位图。 */
        uint32_t sensorless_error; /**< 无感估计器错误位图。 */
        uint32_t controller_error; /**< 控制器错误位图。 */
        uint32_t node_id; /**< 新节点号，0 至 63。 */
        uint32_t requested_state; /**< 请求的轴状态，线上保留全部 32 位。 */
        struct {
            float position; /**< 位置，turn。 */
            float velocity; /**< 速度，turn/s。 */
        } encoder_estimates; /**< 编码器估计值。 */
        struct {
            int32_t shadow_count; /**< 累计计数。 */
            int32_t count_in_cpr; /**< 圈内计数。 */
        } encoder_count; /**< 编码器计数。 */
        struct {
            int32_t control_mode; /**< 控制模式原始值。 */
            int32_t input_mode; /**< 输入模式原始值。 */
        } controller_modes; /**< 控制器模式。 */
        struct {
            float position; /**< 位置，turn。 */
            int16_t velocity_ff; /**< 速度前馈，每计数 0.001 turn/s。 */
            int16_t torque_ff; /**< 转矩前馈，每计数 0.001 N·m。 */
        } set_input_pos; /**< 位置设定。 */
        struct {
            float velocity; /**< 速度，turn/s。 */
            float torque_ff; /**< 转矩前馈，N·m。 */
        } set_input_vel; /**< 速度设定。 */
        float torque; /**< 转矩设定，N·m。 */
        struct {
            float velocity; /**< 非负速度上限，turn/s。 */
            float current; /**< 非负电流上限，A。 */
        } limits; /**< 成对写入的上限。 */
        float traj_vel_limit; /**< 轨迹速度上限，turn/s。 */
        struct {
            float acceleration; /**< 加速度上限，turn/s²。 */
            float deceleration; /**< 减速度上限，turn/s²。 */
        } traj_accel_limits; /**< 轨迹加减速上限。 */
        float traj_inertia; /**< 轨迹惯量，N·m/(turn/s²)。 */
        struct {
            float setpoint; /**< 电流设定，A。 */
            float measured; /**< 实测电流，A。 */
        } iq; /**< q 轴电流。 */
        struct {
            float position; /**< 电角度，rad。 */
            float velocity; /**< 估计转速，turn/s。 */
        } sensorless_estimates; /**< 无感估计。 */
        struct {
            float voltage; /**< 电压，V。 */
            float current; /**< 电流，A。 */
        } bus; /**< 母线反馈。 */
        int32_t linear_count; /**< 线性计数。 */
        float pos_gain; /**< 位置增益。 */
        struct {
            float gain; /**< 速度增益。 */
            float integrator_gain; /**< 速度积分增益。 */
        } vel_gains; /**< 速度环增益。 */
        float adc_voltage; /**< ADC 电压，V。回复不回显 GPIO。 */
        struct {
            uint8_t page; /**< 页号。 */
            uint8_t version; /**< 线格式版本。 */
            uint8_t valid; /**< 快照有效标志原字节。 */
            uint8_t axis_state; /**< 撤能时的轴状态。 */
            uint32_t word; /**< 本页原始 32 位字。 */
        } snapshot; /**< 单页快照，不跨页推断一致性。 */
    } value; /**< 由 kind 选取的消息内容。 */
} odrive_can_v058_message_t;

/**
 * @brief 编码标准经典帧。严格模式下有效设定值和实际进入闭环可喂狗，查询不喂狗。
 * @param[in] node_id 目标节点号 0 至 63。
 * @param[in] message 非空，编码期间有效。写入的浮点须有限，两个上限均须非负。
 * @param[out] frame 非空，成功时写入。查询默认使用数据帧，RTR 须明确选择。
 * @param[out] error 可为空，非空时须与其他参数分开存储。
 * @return 成功为 ODRIVE_CAN_CODEC_OK。错误时 frame 不变。编码不代表已发送或执行。
 */
odrive_can_codec_status_t odrive_can_v058_encode(
    uint32_t node_id, const odrive_can_v058_message_t *message, odrive_can_frame_t *frame,
    odrive_can_codec_error_t *error);

/**
 * @brief 解码时保留未知错误、原始标志和浮点位模式。解码写命令不等于设备已接受该值。
 * @param[in] node_id 本次匹配的节点号 0 至 63。
 * @param[in] frame 非空，数据帧的 data_len 是有效字节数，非空载荷在调用期间须可读。
 * @param[out] message 非空，仅成功时写入。
 * @param[out] error 可为空，非空时须与其他参数分开存储。
 * @return 成功为 ODRIVE_CAN_CODEC_OK，其他节点或保留 ID 返回 ODRIVE_CAN_CODEC_UNRELATED，
 *         不支持的帧格式、命令及错误长度分别返回相应错误。
 */
odrive_can_codec_status_t odrive_can_v058_decode(
    uint32_t node_id, const odrive_can_frame_view_t *frame, odrive_can_v058_message_t *message,
    odrive_can_codec_error_t *error);

/** 原始回复及调用方提供的接收时间。 */
typedef struct {
    odrive_can_v058_message_t response; /**< 已按节点筛选的回复。 */
    uint64_t received_at_us; /**< 同一单调时钟域中的微秒数。 */
} odrive_can_v058_cached_response_t;

/** 每个节点独立零初始化，单一所有者访问。每类一条，快照只保存最后一页。 */
typedef struct {
    odrive_can_v058_cached_response_t entries[12]; /**< 按回复类别排列的内部存储。 */
} odrive_can_v058_cache_t;

/**
 * @brief 保存原始反馈。同一时刻以最后一条为准，不判断控制有效性或查询完成。
 * @param[in,out] cache 每个节点的缓存。为空时不写入。
 * @param[in] response 本节点已解码回复。指针只在调用期间使用，可为空。
 * @param[in] received_at_us 单调接收时刻，单位为微秒。
 * @return 记录成功返回 true。非回复、旧样本或空指针返回 false。
 */
bool odrive_can_v058_cache_record(
    odrive_can_v058_cache_t *cache, const odrive_can_v058_message_t *response, uint64_t received_at_us);

/**
 * @brief 查询原始反馈，调用方根据接收时刻决定是否用于控制。
 * @param[in] cache 零初始化或已写入的缓存，可为空。
 * @param[in] kind 回复类型。
 * @return 借用缓存中的条目，至下一次写入前有效。无该回复、类型错误或空指针返回 NULL。
 */
const odrive_can_v058_cached_response_t *odrive_can_v058_cache_get(
    const odrive_can_v058_cache_t *cache, odrive_can_v058_kind_t kind);

#ifdef __cplusplus
}
#endif

#endif
