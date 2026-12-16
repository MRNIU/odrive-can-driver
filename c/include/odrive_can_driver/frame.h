/* Copyright The odrive-can-protocol Contributors */
/* Copyright The odrive-can-driver Contributors */

/**
 * @file
 * @brief CANSimple 各固件版共用的经典 CAN 帧和编解码诊断。
 */

#ifndef ODRIVE_CAN_DRIVER_FRAME_H
#define ODRIVE_CAN_DRIVER_FRAME_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** CAN 标识符格式。 */
typedef enum {
    ODRIVE_CAN_ID_STANDARD = 1, /**< 11 位标准标识符。 */
    ODRIVE_CAN_ID_EXTENDED,     /**< 扩展标识符，解码时拒绝。 */
} odrive_can_id_kind_t;

/** 调用方提供的 CAN 帧类型。 */
typedef enum {
    ODRIVE_CAN_FRAME_DATA = 1, /**< 经典 CAN 数据帧。 */
    ODRIVE_CAN_FRAME_REMOTE,   /**< 经典 CAN 远程帧（RTR）。 */
    ODRIVE_CAN_FRAME_FD,       /**< CAN FD 数据帧。 */
} odrive_can_frame_kind_t;

/** 供解码使用的 CAN 帧视图，数据缓冲区由调用方持有。 */
typedef struct {
    odrive_can_id_kind_t id_kind;   /**< 标识符格式。 */
    uint32_t id;                    /**< 标识符数值，去除底层传输标志位。 */
    odrive_can_frame_kind_t kind;   /**< 帧类型。 */
    const uint8_t *data;            /**< 非空经典 CAN 数据帧的载荷缓冲区，至少可读 data_len 字节。RTR 忽略此字段。 */
    size_t data_len;                /**< 经典 CAN 数据帧的实际有效载荷字节数。RTR 忽略此字段。 */
    uint8_t dlc;                   /**< 底层报告的 DLC，解码时仅用于 RTR。 */
} odrive_can_frame_view_t;

/** 编码得到的 11 位标准经典 CAN 帧。 */
typedef struct {
    uint16_t id;                    /**< 11 位标识符数值。 */
    odrive_can_frame_kind_t kind;   /**< 数据帧或远程帧。 */
    uint8_t dlc;                   /**< 线上 DLC，远程帧也保留该值。 */
    uint8_t data_len;              /**< 有效载荷字节数，远程帧为 0。 */
    uint8_t data[8];               /**< 固定长度的可读缓冲区，有效载荷之后的字节均补 0。 */
} odrive_can_frame_t;

/** 协议编解码结果。 */
typedef enum {
    ODRIVE_CAN_CODEC_OK = 0,               /**< 已输出帧或消息。 */
    ODRIVE_CAN_CODEC_UNRELATED,            /**< 标准帧属于其他节点，或命令号未知或保留。 */
    ODRIVE_CAN_CODEC_INVALID_ARGUMENT,     /**< 必需指针为空，或类型字段无效。 */
    ODRIVE_CAN_CODEC_INVALID_NODE_ID,      /**< 节点号大于 63。 */
    ODRIVE_CAN_CODEC_NON_FINITE,           /**< 写命令的浮点字段为 NaN 或无穷。 */
    ODRIVE_CAN_CODEC_INVALID_STANDARD_ID,  /**< 标准 ID 超过 0x07ff。 */
    ODRIVE_CAN_CODEC_UNSUPPORTED_EXTENDED_ID, /**< 扩展 CAN ID 不受支持。 */
    ODRIVE_CAN_CODEC_UNSUPPORTED_CAN_FD,   /**< 本节点的已知命令不接受 CAN FD 帧。 */
    ODRIVE_CAN_CODEC_UNSUPPORTED_COMMAND,  /**< 当前固件未实现本节点的命令 0x08。 */
    ODRIVE_CAN_CODEC_INVALID_FRAME_KIND,   /**< 该命令号不接受远程帧。 */
    ODRIVE_CAN_CODEC_INVALID_LENGTH,       /**< 数据帧的有效载荷长度与协议定义不符。 */
    ODRIVE_CAN_CODEC_INVALID_REMOTE_DLC,   /**< 远程帧的 DLC 大于 8。 */
} odrive_can_codec_status_t;

/** ODRIVE_CAN_CODEC_NON_FINITE 错误所指的字段。 */
typedef enum {
    ODRIVE_CAN_FLOAT_FIELD_NONE = 0, /**< 无浮点诊断字段。 */
    ODRIVE_CAN_FLOAT_FIELD_POSITION, /**< 位置设定值。 */
    ODRIVE_CAN_FLOAT_FIELD_VELOCITY, /**< 速度设定值或上限。 */
    ODRIVE_CAN_FLOAT_FIELD_TORQUE_FF, /**< 转矩前馈。 */
    ODRIVE_CAN_FLOAT_FIELD_TORQUE, /**< 转矩设定值。 */
    ODRIVE_CAN_FLOAT_FIELD_ACCELERATION, /**< 轨迹加速度。 */
    ODRIVE_CAN_FLOAT_FIELD_DECELERATION, /**< 轨迹减速度。 */
    ODRIVE_CAN_FLOAT_FIELD_INERTIA, /**< 轨迹惯量。 */
    ODRIVE_CAN_FLOAT_FIELD_CURRENT, /**< 电流限。 */
    ODRIVE_CAN_FLOAT_FIELD_GAIN, /**< 位置或速度增益。 */
    ODRIVE_CAN_FLOAT_FIELD_INTEGRATOR_GAIN, /**< 速度积分增益。 */
} odrive_can_float_field_t;

/** 可选的编解码诊断信息，除 status 外，不适用的字段均为 0。 */
typedef struct {
    odrive_can_codec_status_t status; /**< 与编解码函数返回值相同。 */
    uint32_t value;       /**< 出错的节点号、标准 ID 或远程帧 DLC。 */
    uint8_t command_id;  /**< 命令未实现、RTR 帧类型错误或长度不符时的 5 位线上命令号。 */
    size_t expected_length; /**< ODRIVE_CAN_CODEC_INVALID_LENGTH 所要求的载荷字节数。 */
    size_t actual_length;   /**< ODRIVE_CAN_CODEC_INVALID_LENGTH 所报告的实际载荷字节数。 */
    odrive_can_float_field_t field; /**< ODRIVE_CAN_CODEC_NON_FINITE 所指的写命令字段。 */
} odrive_can_codec_error_t;

/**
 * @brief 借用协议编码器返回的标准经典 CAN 帧。
 * @param[in] frame 可为空。非空时在视图使用期间须保持帧的内容与存储有效。
 * @return 借用原缓冲区的视图。输入为空时返回无效的全零视图。
 */
static inline odrive_can_frame_view_t odrive_can_frame_view(const odrive_can_frame_t *frame)
{
    odrive_can_frame_view_t view = {ODRIVE_CAN_ID_STANDARD, 0, ODRIVE_CAN_FRAME_DATA, NULL, 0, 0};
    if (frame == NULL) {
        view.id_kind = (odrive_can_id_kind_t)0;
        view.kind = (odrive_can_frame_kind_t)0;
        return view;
    }
    view.id = frame->id;
    view.kind = frame->kind;
    view.data = frame->data;
    view.data_len = frame->data_len;
    view.dlc = frame->dlc;
    return view;
}

#ifdef __cplusplus
}
#endif

#endif
