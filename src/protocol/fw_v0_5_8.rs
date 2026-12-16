// Copyright The odrive-can-protocol Contributors
// Copyright The odrive-can-driver Contributors

//! ssXue MKS ODrive MINI `mks-fw-v0.5.8` 的经典 CANSimple。
//!
//! [固件实现](https://github.com/ssXue/mks-odrive-mini-firmware/blob/6497278492b05b4b1711050a83a1cf13038fb62c/Firmware/communication/can/can_simple.cpp)
//! 与 0.5.1 复用多个命令号，调用方须先确定固件版本。节点范围和帧类型共用，
//! 写命令、请求、回复和原始缓存独立。单操作槽 [`crate::Driver`] 只使用 0.5.1。
//!
//! ```
//! use odrive_can_driver::{Instant, protocol::fw_v0_5_8::*};
//! let node = NodeId::new(1).unwrap();
//! let request = encode(node, Message::Request(Query::MotorError)).unwrap();
//! assert_eq!((request.id(), request.dlc(), request.is_remote()), (0x23, 0, false));
//! let bits = 1_u64 << 34;
//! let reply = encode(node, Message::Response(Response::MotorError(bits))).unwrap();
//! let mut cache = ResponseCache::default();
//! if let Some(Message::Response(value)) = decode(node, reply.as_ref()).unwrap() {
//!     cache.record(value, Instant::from_micros(100));
//! }
//! assert_eq!(cache.get(ResponseKind::MotorError).unwrap().response, Response::MotorError(bits));
//! ```

use core::fmt;

use super::wire::{f32_at, i16_at, put_f32, put_i16, put_u32, require_len, u32_at};
pub use super::{DecodeError, NodeId};
use super::{EncodedFrame, FrameId, FramePayload, FrameRef};
mod cache;
pub use cache::{CachedResponse, ResponseCache, ResponseKind};

const COMMAND_MASK: u16 = 0x1f;
const MAX_STANDARD_ID: u16 = 0x07ff;

const HEARTBEAT: u8 = 0x01;
const ESTOP: u8 = 0x02;
const MOTOR_ERROR: u8 = 0x03;
const ENCODER_ERROR: u8 = 0x04;
const SENSORLESS_ERROR: u8 = 0x05;
const SET_AXIS_NODE_ID: u8 = 0x06;
const SET_AXIS_REQUESTED_STATE: u8 = 0x07;
const SET_AXIS_STARTUP_CONFIG: u8 = 0x08;
const ENCODER_ESTIMATES: u8 = 0x09;
const ENCODER_COUNT: u8 = 0x0a;
const SET_CONTROLLER_MODES: u8 = 0x0b;
const SET_INPUT_POS: u8 = 0x0c;
const SET_INPUT_VEL: u8 = 0x0d;
const SET_INPUT_TORQUE: u8 = 0x0e;
const SET_LIMITS: u8 = 0x0f;
const START_ANTICOGGING: u8 = 0x10;
const SET_TRAJ_VEL_LIMIT: u8 = 0x11;
const SET_TRAJ_ACCEL_LIMITS: u8 = 0x12;
const SET_TRAJ_INERTIA: u8 = 0x13;
const IQ: u8 = 0x14;
const SENSORLESS_ESTIMATES: u8 = 0x15;
const REBOOT: u8 = 0x16;
const BUS_VOLTAGE_CURRENT: u8 = 0x17;
const CLEAR_ERRORS: u8 = 0x18;
const SET_LINEAR_COUNT: u8 = 0x19;
const SET_POS_GAIN: u8 = 0x1a;
const SET_VEL_GAINS: u8 = 0x1b;
const ADC_VOLTAGE: u8 = 0x1c;
const CONTROLLER_ERROR: u8 = 0x1d;
const FAULT_SNAPSHOT: u8 = 0x1e;

/// 空闲状态。
pub const AXIS_IDLE: u8 = 1;
/// 闭环控制状态。
pub const AXIS_CLOSED_LOOP: u8 = 8;
/// 心跳 controller_flags 内的控制器错误位。
pub const CONTROLLER_ERROR_FLAG: u8 = 0x01;
/// 心跳 controller_flags 内的轨迹完成位。
pub const TRAJECTORY_DONE: u8 = 0x80;

/// 主机发送给轴的写命令。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Command {
    /// 请求轴进入急停故障状态。
    Estop,
    /// 设置轴的 CAN 节点号。
    SetAxisNodeId {
        /// 新节点号。
        node_id: NodeId,
    },
    /// 设置请求轴状态。
    SetAxisRequestedState {
        /// 请求的状态原始值。
        state: u32,
    },
    /// 设置控制器控制模式与输入模式。
    SetControllerModes {
        /// 控制模式原始枚举值。
        control_mode: i32,
        /// 输入模式原始枚举值。
        input_mode: i32,
    },
    /// 设置位置与两个原始千分之一单位前馈值。
    SetInputPos {
        /// 位置设定值，单位为转（turn）。
        position: f32,
        /// 速度前馈的原始 `i16` 值，每个计数为 `0.001 turn/s`。
        velocity_ff: i16,
        /// 转矩前馈的原始 `i16` 值，每个计数为 `0.001 N·m`。
        torque_ff: i16,
    },
    /// 设置速度与转矩前馈。
    SetInputVel {
        /// 速度设定值，单位为 `turn/s`。
        velocity: f32,
        /// 转矩前馈值，单位为 `N·m`。
        torque_ff: f32,
    },
    /// 设置转矩。
    SetInputTorque {
        /// 转矩设定值，单位为 `N·m`。
        torque: f32,
    },
    /// 成对写入速度和电流上限，两个值都必须非负。
    SetLimits {
        /// 速度上限，单位为 `turn/s`。
        velocity: f32,
        /// 电流上限，单位为 A。
        current: f32,
    },
    /// 启动抗齿槽校准。
    StartAnticogging,
    /// 设置轨迹速度限制。
    SetTrajVelLimit {
        /// 轨迹速度限制值，单位为 `turn/s`。
        velocity: f32,
    },
    /// 设置轨迹加速度与减速度限制。
    SetTrajAccelLimits {
        /// 轨迹加速度限制值，单位为 `turn/s²`。
        acceleration: f32,
        /// 轨迹减速度限制值，单位为 `turn/s²`。
        deceleration: f32,
    },
    /// 设置轨迹惯量。
    SetTrajInertia {
        /// 轨迹惯量配置值，单位为 `N·m/(turn/s²)`。
        inertia: f32,
    },
    /// 让设备复位。
    Reboot,
    /// 清除设备错误。
    ClearErrors,
    /// 设置编码器线性计数。
    SetLinearCount(i32),
    /// 设置位置增益。
    SetPosGain(f32),
    /// 设置速度环增益。
    SetVelGains {
        /// 速度增益。
        gain: f32,
        /// 速度积分增益。
        integrator_gain: f32,
    },
}

/// 主机读取请求。GPIO 和快照页必须用单字节数据帧指定。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Query {
    /// 读取电机错误位图。
    MotorError,
    /// 读取编码器错误位图。
    EncoderError,
    /// 读取无感估算器错误位图。
    SensorlessError,
    /// 读取编码器位置和速度估算。
    EncoderEstimates,
    /// 读取编码器计数。
    EncoderCount,
    /// 读取 q 轴电流。
    Iq,
    /// 读取无感位置和速度估算。
    SensorlessEstimates,
    /// 读取母线电压和电流。
    BusVoltageCurrent,
    /// 读取指定 GPIO 的 ADC 电压，固件决定 GPIO 是否存在。
    AdcVoltage(u8),
    /// 读取控制器错误。
    ControllerError,
    /// 读取故障快照的单页，编码页号为 0 至 13。
    FaultSnapshot(u8),
}

/// 轴发送的遥测或查询响应。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Response {
    /// 周期性心跳，包含轴错误位图和当前状态。
    Heartbeat {
        /// 轴错误位图；未知位原样保留。
        axis_error: u32,
        /// 当前轴状态；未知值原样保留。
        axis_state: u8,
        /// 电机标志原字节。
        motor_flags: u8,
        /// 编码器标志原字节。
        encoder_flags: u8,
        /// 控制器标志原字节，包括 [`CONTROLLER_ERROR_FLAG`] 和 [`TRAJECTORY_DONE`]。
        controller_flags: u8,
    },
    /// 电机错误位图。
    MotorError(u64),
    /// 编码器错误位图。
    EncoderError(u32),
    /// 无感估算器错误位图。
    SensorlessError(u32),
    /// 编码器位置与速度估算。
    EncoderEstimates {
        /// 位置估算，单位为转（turn）。
        position: f32,
        /// 速度估算，单位为 `turn/s`。
        velocity: f32,
    },
    /// 编码器计数。
    EncoderCount {
        /// Shadow count。
        shadow_count: i32,
        /// 当前圈内的编码器计数。
        count_in_cpr: i32,
    },
    /// q 轴电流设定与测量值。
    Iq {
        /// q 轴电流设定值，单位为安培（A）。
        setpoint: f32,
        /// q 轴电流测量值，单位为安培（A）。
        measured: f32,
    },
    /// 无感估算的位置与速度。
    SensorlessEstimates {
        /// PLL 位置，单位为弧度（rad）。
        position: f32,
        /// 估算速度，单位为 `turn/s`。
        velocity: f32,
    },
    /// 母线电压和电流。
    BusVoltageCurrent {
        /// 电压，单位为 V。
        voltage: f32,
        /// 带符号电流，单位为 A。
        current: f32,
    },
    /// ADC 电压，单位为 V，回复不回显 GPIO。
    AdcVoltage(f32),
    /// 控制器错误位图。
    ControllerError(u32),
    /// 单页故障快照。保留未知版本和页号，不保证多页属于同一次故障。
    FaultSnapshot {
        /// 页号。
        page: u8,
        /// 快照版本。
        version: u8,
        /// 有效标志原字节。
        valid: u8,
        /// 撤能时的轴状态。
        axis_state: u8,
        /// 本页的原始数据字。
        word: u32,
    },
}

/// 可以出现在线上的任一 CANSimple 消息方向。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Message {
    /// 主机到轴的写命令。
    Command(Command),
    /// 数据帧查询。普通查询零载荷，ADC 和快照各携带一个字节。
    Request(Query),
    /// 经典远程帧查询，不能用于需要参数的请求。
    RemoteRequest {
        /// 查询内容。
        query: Query,
        /// 远程帧 DLC，取值 0 至 8。
        dlc: u8,
    },
    /// 轴到主机的心跳或读取响应。
    Response(Response),
}

/// 消息无法编码为 0.5.8 经典 CAN 帧。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EncodeError {
    /// 写命令字段为 NaN 或无穷。
    NonFinite {
        /// 非有限数对应的字段名。
        field: &'static str,
    },
    /// 速度或电流上限为负，或快照页号超过 13。
    OutOfRange {
        /// 超出范围的字段名。
        field: &'static str,
    },
    /// 远程帧不能携带查询参数。
    InvalidFrameKind,
    /// 远程帧的 DLC 大于 8。
    InvalidRemoteDlc(u8),
}

impl fmt::Display for EncodeError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFinite { field } => write!(formatter, "non-finite CAN command field: {field}"),
            Self::OutOfRange { field } => write!(formatter, "CAN field out of range: {field}"),
            Self::InvalidFrameKind => formatter.write_str("query requires a data frame"),
            Self::InvalidRemoteDlc(dlc) => write!(formatter, "invalid remote DLC: {dlc}"),
        }
    }
}

impl core::error::Error for EncodeError {}

/// 编码 11 位标准经典帧。写命令须为有限值，回复原样保留浮点位模式。
///
/// 严格 watchdog 模式下，查询不喂狗，固件接受设定值和实际进入闭环时可喂狗。
/// 编码不发送帧，不证明固件接收或执行。短写命令总是编码为最短长度。
pub fn encode(node: NodeId, message: Message) -> Result<EncodedFrame, EncodeError> {
    let (command_id, data, len, rtr) = match message {
        Message::Command(command) => encode_command(command)?,
        Message::Response(response) => encode_response(response),
        Message::Request(query) => {
            let (id, argument) = query.wire();
            if matches!(query, Query::FaultSnapshot(14..)) {
                return Err(EncodeError::OutOfRange { field: "page" });
            }
            let mut data = [0; 8];
            data[0] = argument.unwrap_or(0);
            (id, data, u8::from(argument.is_some()), false)
        }
        Message::RemoteRequest { query, dlc } => {
            if dlc > 8 {
                return Err(EncodeError::InvalidRemoteDlc(dlc));
            }
            let (id, argument) = query.wire();
            if argument.is_some() {
                return Err(EncodeError::InvalidFrameKind);
            }
            (id, [0; 8], dlc, true)
        }
    };
    let id = (u16::from(node.get()) << 5) | u16::from(command_id);
    Ok(EncodedFrame::new(id, data, len, rtr))
}

impl Query {
    fn wire(self) -> (u8, Option<u8>) {
        match self {
            Self::MotorError => (MOTOR_ERROR, None),
            Self::EncoderError => (ENCODER_ERROR, None),
            Self::SensorlessError => (SENSORLESS_ERROR, None),
            Self::EncoderEstimates => (ENCODER_ESTIMATES, None),
            Self::EncoderCount => (ENCODER_COUNT, None),
            Self::Iq => (IQ, None),
            Self::SensorlessEstimates => (SENSORLESS_ESTIMATES, None),
            Self::BusVoltageCurrent => (BUS_VOLTAGE_CURRENT, None),
            Self::ControllerError => (CONTROLLER_ERROR, None),
            Self::AdcVoltage(gpio) => (ADC_VOLTAGE, Some(gpio)),
            Self::FaultSnapshot(page) => (FAULT_SNAPSHOT, Some(page)),
        }
    }

    fn without_argument(id: u8) -> Option<Self> {
        Some(match id {
            MOTOR_ERROR => Self::MotorError,
            ENCODER_ERROR => Self::EncoderError,
            SENSORLESS_ERROR => Self::SensorlessError,
            ENCODER_ESTIMATES => Self::EncoderEstimates,
            ENCODER_COUNT => Self::EncoderCount,
            IQ => Self::Iq,
            SENSORLESS_ESTIMATES => Self::SensorlessEstimates,
            BUS_VOLTAGE_CURRENT => Self::BusVoltageCurrent,
            CONTROLLER_ERROR => Self::ControllerError,
            _ => return None,
        })
    }
}

fn finite(value: f32, field: &'static str) -> Result<(), EncodeError> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(EncodeError::NonFinite { field })
    }
}

fn encode_command(command: Command) -> Result<(u8, [u8; 8], u8, bool), EncodeError> {
    let mut data = [0; 8];
    let (command_id, len) = match command {
        Command::Estop => (ESTOP, 0),
        Command::SetAxisNodeId { node_id } => {
            put_u32(&mut data, 0, u32::from(node_id.get()));
            (SET_AXIS_NODE_ID, 4)
        }
        Command::SetAxisRequestedState { state } => {
            put_u32(&mut data, 0, state);
            (SET_AXIS_REQUESTED_STATE, 4)
        }
        Command::SetControllerModes {
            control_mode,
            input_mode,
        } => {
            put_u32(&mut data, 0, control_mode as u32);
            put_u32(&mut data, 4, input_mode as u32);
            (SET_CONTROLLER_MODES, 8)
        }
        Command::SetInputPos {
            position,
            velocity_ff,
            torque_ff,
        } => {
            finite(position, "position")?;
            put_f32(&mut data, 0, position);
            put_i16(&mut data, 4, velocity_ff);
            put_i16(&mut data, 6, torque_ff);
            (SET_INPUT_POS, 8)
        }
        Command::SetInputVel {
            velocity,
            torque_ff,
        } => {
            finite(velocity, "velocity")?;
            finite(torque_ff, "torque_ff")?;
            put_f32(&mut data, 0, velocity);
            put_f32(&mut data, 4, torque_ff);
            (SET_INPUT_VEL, 8)
        }
        Command::SetInputTorque { torque } => {
            finite(torque, "torque")?;
            put_f32(&mut data, 0, torque);
            (SET_INPUT_TORQUE, 4)
        }
        Command::SetLimits { velocity, current } => {
            finite(velocity, "velocity")?;
            finite(current, "current")?;
            if velocity < 0.0 {
                return Err(EncodeError::OutOfRange { field: "velocity" });
            }
            if current < 0.0 {
                return Err(EncodeError::OutOfRange { field: "current" });
            }
            put_f32(&mut data, 0, velocity);
            put_f32(&mut data, 4, current);
            (SET_LIMITS, 8)
        }
        Command::StartAnticogging => (START_ANTICOGGING, 0),
        Command::SetTrajVelLimit { velocity } => {
            finite(velocity, "velocity")?;
            put_f32(&mut data, 0, velocity);
            (SET_TRAJ_VEL_LIMIT, 4)
        }
        Command::SetTrajAccelLimits {
            acceleration,
            deceleration,
        } => {
            finite(acceleration, "acceleration")?;
            finite(deceleration, "deceleration")?;
            put_f32(&mut data, 0, acceleration);
            put_f32(&mut data, 4, deceleration);
            (SET_TRAJ_ACCEL_LIMITS, 8)
        }
        Command::SetTrajInertia { inertia } => {
            finite(inertia, "inertia")?;
            put_f32(&mut data, 0, inertia);
            (SET_TRAJ_INERTIA, 4)
        }
        Command::Reboot => (REBOOT, 0),
        Command::ClearErrors => (CLEAR_ERRORS, 0),
        Command::SetLinearCount(count) => {
            put_u32(&mut data, 0, count as u32);
            (SET_LINEAR_COUNT, 4)
        }
        Command::SetPosGain(gain) => {
            finite(gain, "gain")?;
            put_f32(&mut data, 0, gain);
            (SET_POS_GAIN, 4)
        }
        Command::SetVelGains {
            gain,
            integrator_gain,
        } => {
            finite(gain, "gain")?;
            finite(integrator_gain, "integrator_gain")?;
            put_f32(&mut data, 0, gain);
            put_f32(&mut data, 4, integrator_gain);
            (SET_VEL_GAINS, 8)
        }
    };
    Ok((command_id, data, len, false))
}

fn encode_response(response: Response) -> (u8, [u8; 8], u8, bool) {
    let mut data = [0; 8];
    let command_id = match response {
        Response::Heartbeat {
            axis_error,
            axis_state,
            motor_flags,
            encoder_flags,
            controller_flags,
        } => {
            put_u32(&mut data, 0, axis_error);
            data[4..].copy_from_slice(&[axis_state, motor_flags, encoder_flags, controller_flags]);
            HEARTBEAT
        }
        Response::MotorError(error) => {
            data = error.to_le_bytes();
            MOTOR_ERROR
        }
        Response::EncoderError(error) => {
            put_u32(&mut data, 0, error);
            ENCODER_ERROR
        }
        Response::SensorlessError(error) => {
            put_u32(&mut data, 0, error);
            SENSORLESS_ERROR
        }
        Response::EncoderEstimates { position, velocity } => {
            put_f32(&mut data, 0, position);
            put_f32(&mut data, 4, velocity);
            ENCODER_ESTIMATES
        }
        Response::EncoderCount {
            shadow_count,
            count_in_cpr,
        } => {
            put_u32(&mut data, 0, shadow_count as u32);
            put_u32(&mut data, 4, count_in_cpr as u32);
            ENCODER_COUNT
        }
        Response::Iq { setpoint, measured } => {
            put_f32(&mut data, 0, setpoint);
            put_f32(&mut data, 4, measured);
            IQ
        }
        Response::SensorlessEstimates { position, velocity } => {
            put_f32(&mut data, 0, position);
            put_f32(&mut data, 4, velocity);
            SENSORLESS_ESTIMATES
        }
        Response::BusVoltageCurrent { voltage, current } => {
            put_f32(&mut data, 0, voltage);
            put_f32(&mut data, 4, current);
            BUS_VOLTAGE_CURRENT
        }
        Response::AdcVoltage(voltage) => {
            put_f32(&mut data, 0, voltage);
            ADC_VOLTAGE
        }
        Response::ControllerError(error) => {
            put_u32(&mut data, 0, error);
            CONTROLLER_ERROR
        }
        Response::FaultSnapshot {
            page,
            version,
            valid,
            axis_state,
            word,
        } => {
            data[..4].copy_from_slice(&[page, version, valid, axis_state]);
            put_u32(&mut data, 4, word);
            FAULT_SNAPSHOT
        }
    };
    (command_id, data, 8, false)
}

/// 解码本节点的经典 CAN 帧。其他节点和保留 ID 返回 `Ok(None)`，扩展帧、本节点
/// 的 0x08、CAN FD、错误帧型或长度返回错误。保留未知状态、错误位和原始浮点。
///
/// 读取写命令或查询反映线上内容，不证明设备接受了其值。查询、回复和心跳
/// 分别按帧形态和命令号区分，短回复不会当作零扩展后的完整数据。
pub fn decode(node: NodeId, frame: FrameRef<'_>) -> Result<Option<Message>, DecodeError> {
    let id = match frame.id {
        FrameId::Standard(id) if id <= MAX_STANDARD_ID => id,
        FrameId::Standard(id) => return Err(DecodeError::InvalidStandardId(id)),
        FrameId::Extended(_) => return Err(DecodeError::UnsupportedExtendedId),
    };
    if u32::from(id >> 5) != u32::from(node.get()) {
        return Ok(None);
    }
    let command_id = (id & COMMAND_MASK) as u8;
    if command_id == SET_AXIS_STARTUP_CONFIG {
        return Err(DecodeError::UnsupportedCommand { command_id });
    }
    if !(HEARTBEAT..=FAULT_SNAPSHOT).contains(&command_id) {
        return Ok(None);
    }

    match frame.payload {
        FramePayload::Fd(_) => Err(DecodeError::UnsupportedCanFd),
        FramePayload::Remote { dlc } => {
            if dlc > 8 {
                return Err(DecodeError::InvalidRemoteDlc { dlc });
            }
            let query = Query::without_argument(command_id)
                .ok_or(DecodeError::InvalidFrameKind { command_id })?;
            Ok(Some(Message::RemoteRequest { query, dlc }))
        }
        FramePayload::Data(data) => decode_data(command_id, data),
    }
}

fn decode_data(command_id: u8, data: &[u8]) -> Result<Option<Message>, DecodeError> {
    use Message::{Command as Cmd, Response as Resp};
    let query = match (command_id, data) {
        (ADC_VOLTAGE, [gpio]) => Some(Query::AdcVoltage(*gpio)),
        (FAULT_SNAPSHOT, [page]) => Some(Query::FaultSnapshot(*page)),
        (_, []) => Query::without_argument(command_id),
        _ => None,
    };
    if let Some(query) = query {
        return Ok(Some(Message::Request(query)));
    }

    // can_has_data_payload 允许状态和转矩请求补齐到 8 字节。
    let expected = match command_id {
        ESTOP | START_ANTICOGGING | REBOOT | CLEAR_ERRORS => 0,
        SET_AXIS_REQUESTED_STATE | SET_INPUT_TORQUE if data.len() == 8 => 8,
        SET_AXIS_NODE_ID
        | SET_AXIS_REQUESTED_STATE
        | SET_INPUT_TORQUE
        | SET_TRAJ_VEL_LIMIT
        | SET_TRAJ_INERTIA
        | SET_LINEAR_COUNT
        | SET_POS_GAIN => 4,
        _ => 8,
    };
    require_len(command_id, data, expected)?;

    let message = match command_id {
        HEARTBEAT => Resp(Response::Heartbeat {
            axis_error: u32_at(data, 0),
            axis_state: data[4],
            motor_flags: data[5],
            encoder_flags: data[6],
            controller_flags: data[7],
        }),
        ESTOP => Cmd(Command::Estop),
        MOTOR_ERROR => Resp(Response::MotorError(
            u64::from(u32_at(data, 0)) | u64::from(u32_at(data, 4)) << 32,
        )),
        ENCODER_ERROR => Resp(Response::EncoderError(u32_at(data, 0))),
        SENSORLESS_ERROR => Resp(Response::SensorlessError(u32_at(data, 0))),
        SET_AXIS_NODE_ID => {
            let id = u32_at(data, 0);
            let node_id = NodeId::new(id).map_err(|_| DecodeError::InvalidNodeId(id))?;
            Cmd(Command::SetAxisNodeId { node_id })
        }
        SET_AXIS_REQUESTED_STATE => Cmd(Command::SetAxisRequestedState {
            state: u32_at(data, 0),
        }),
        ENCODER_ESTIMATES => Resp(Response::EncoderEstimates {
            position: f32_at(data, 0),
            velocity: f32_at(data, 4),
        }),
        ENCODER_COUNT => Resp(Response::EncoderCount {
            shadow_count: u32_at(data, 0) as i32,
            count_in_cpr: u32_at(data, 4) as i32,
        }),
        SET_CONTROLLER_MODES => Cmd(Command::SetControllerModes {
            control_mode: u32_at(data, 0) as i32,
            input_mode: u32_at(data, 4) as i32,
        }),
        SET_INPUT_POS => Cmd(Command::SetInputPos {
            position: f32_at(data, 0),
            velocity_ff: i16_at(data, 4),
            torque_ff: i16_at(data, 6),
        }),
        SET_INPUT_VEL => Cmd(Command::SetInputVel {
            velocity: f32_at(data, 0),
            torque_ff: f32_at(data, 4),
        }),
        SET_INPUT_TORQUE => Cmd(Command::SetInputTorque {
            torque: f32_at(data, 0),
        }),
        SET_LIMITS => Cmd(Command::SetLimits {
            velocity: f32_at(data, 0),
            current: f32_at(data, 4),
        }),
        START_ANTICOGGING => Cmd(Command::StartAnticogging),
        SET_TRAJ_VEL_LIMIT => Cmd(Command::SetTrajVelLimit {
            velocity: f32_at(data, 0),
        }),
        SET_TRAJ_ACCEL_LIMITS => Cmd(Command::SetTrajAccelLimits {
            acceleration: f32_at(data, 0),
            deceleration: f32_at(data, 4),
        }),
        SET_TRAJ_INERTIA => Cmd(Command::SetTrajInertia {
            inertia: f32_at(data, 0),
        }),
        IQ => Resp(Response::Iq {
            setpoint: f32_at(data, 0),
            measured: f32_at(data, 4),
        }),
        SENSORLESS_ESTIMATES => Resp(Response::SensorlessEstimates {
            position: f32_at(data, 0),
            velocity: f32_at(data, 4),
        }),
        REBOOT => Cmd(Command::Reboot),
        BUS_VOLTAGE_CURRENT => Resp(Response::BusVoltageCurrent {
            voltage: f32_at(data, 0),
            current: f32_at(data, 4),
        }),
        CLEAR_ERRORS => Cmd(Command::ClearErrors),
        SET_LINEAR_COUNT => Cmd(Command::SetLinearCount(u32_at(data, 0) as i32)),
        SET_POS_GAIN => Cmd(Command::SetPosGain(f32_at(data, 0))),
        SET_VEL_GAINS => Cmd(Command::SetVelGains {
            gain: f32_at(data, 0),
            integrator_gain: f32_at(data, 4),
        }),
        ADC_VOLTAGE => Resp(Response::AdcVoltage(f32_at(data, 0))),
        CONTROLLER_ERROR => Resp(Response::ControllerError(u32_at(data, 0))),
        FAULT_SNAPSHOT => Resp(Response::FaultSnapshot {
            page: data[0],
            version: data[1],
            valid: data[2],
            axis_state: data[3],
            word: u32_at(data, 4),
        }),
        _ => return Ok(None),
    };
    Ok(Some(message))
}
