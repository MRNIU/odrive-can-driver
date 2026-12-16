// Copyright The odrive-can-driver Contributors

//! 每节点的原始回复缓存，完全由调用方提供接收事件时间和节点分发。

use super::Response;
use crate::Instant;

/// 反馈类别。ADC 不区分 GPIO，快照不合并多页。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResponseKind {
    /// 心跳。
    Heartbeat,
    /// 电机错误。
    MotorError,
    /// 编码器错误。
    EncoderError,
    /// 无感估计器错误。
    SensorlessError,
    /// 编码器位置和速度。
    EncoderEstimates,
    /// 编码器计数。
    EncoderCount,
    /// q 轴电流。
    Iq,
    /// 无感估计。
    SensorlessEstimates,
    /// 母线电压和电流。
    BusVoltageCurrent,
    /// ADC 电压。
    AdcVoltage,
    /// 控制器错误。
    ControllerError,
    /// 最近一页故障快照。
    FaultSnapshot,
}

impl Response {
    /// 返回该回复占用的缓存类别。
    pub fn kind(&self) -> ResponseKind {
        match self {
            Self::Heartbeat { .. } => ResponseKind::Heartbeat,
            Self::MotorError(_) => ResponseKind::MotorError,
            Self::EncoderError(_) => ResponseKind::EncoderError,
            Self::SensorlessError(_) => ResponseKind::SensorlessError,
            Self::EncoderEstimates { .. } => ResponseKind::EncoderEstimates,
            Self::EncoderCount { .. } => ResponseKind::EncoderCount,
            Self::Iq { .. } => ResponseKind::Iq,
            Self::SensorlessEstimates { .. } => ResponseKind::SensorlessEstimates,
            Self::BusVoltageCurrent { .. } => ResponseKind::BusVoltageCurrent,
            Self::AdcVoltage(_) => ResponseKind::AdcVoltage,
            Self::ControllerError(_) => ResponseKind::ControllerError,
            Self::FaultSnapshot { .. } => ResponseKind::FaultSnapshot,
        }
    }
}

/// 已按节点分发的原始回复及其接收事件时间。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CachedResponse {
    /// 设备回复。
    pub response: Response,
    /// 同一单调微秒时钟域的接收时刻。
    pub received_at: Instant,
}

/// 每节点使用一个独立缓存，每类只存最近一条。默认值为空。
#[derive(Clone, Copy, Debug, Default)]
pub struct ResponseCache {
    entries: [Option<CachedResponse>; 12],
}

impl ResponseCache {
    /// 按类别取原始值和接收时刻。读缓存不发送查询或喂狗。
    pub fn get(&self, kind: ResponseKind) -> Option<CachedResponse> {
        self.entries[kind as usize]
    }

    /// 记录回复。更早的同类样本返回 `false`，同一微秒的最后一次写入生效。
    /// 缓存不判定控制有效性、设备状态是否新鲜或查询是否完成。
    pub fn record(&mut self, response: Response, received_at: Instant) -> bool {
        let entry = &mut self.entries[response.kind() as usize];
        if entry.is_some_and(|old| old.received_at > received_at) {
            return false;
        }
        *entry = Some(CachedResponse {
            response,
            received_at,
        });
        true
    }
}
