// Copyright The odrive-can-protocol Contributors
// Copyright The odrive-can-driver Contributors

//! 固件版本共用的经典 CAN 载荷长度检查和小端转换。

use super::DecodeError;

pub(super) fn require_len(command_id: u8, data: &[u8], expected: u8) -> Result<(), DecodeError> {
    let actual = data.len();
    if actual == usize::from(expected) {
        Ok(())
    } else {
        Err(DecodeError::InvalidLength {
            command_id,
            expected,
            actual,
        })
    }
}

pub(super) fn put_u32(data: &mut [u8; 8], offset: usize, value: u32) {
    data[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}

pub(super) fn put_i16(data: &mut [u8; 8], offset: usize, value: i16) {
    data[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
}

pub(super) fn put_f32(data: &mut [u8; 8], offset: usize, value: f32) {
    put_u32(data, offset, value.to_bits());
}

pub(super) fn u32_at(data: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([
        data[offset],
        data[offset + 1],
        data[offset + 2],
        data[offset + 3],
    ])
}

pub(super) fn i16_at(data: &[u8], offset: usize) -> i16 {
    i16::from_le_bytes([data[offset], data[offset + 1]])
}

pub(super) fn f32_at(data: &[u8], offset: usize) -> f32 {
    f32::from_bits(u32_at(data, offset))
}
