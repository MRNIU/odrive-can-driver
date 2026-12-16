// Copyright The odrive-can-protocol Contributors
// Copyright The odrive-can-driver Contributors

//! ssXue MINI 0.5.8 固定字节和原始缓存边界。

use super::{decode_error, field_bits, input_frame, payload_bytes, unsigned_number};
use odrive_can_driver::{Instant, protocol::fw_v0_5_8::*};

fn expected_message(tag: &str, fields: &[u32]) -> Message {
    let float = f32::from_bits;

    let command = match (tag, fields) {
        ("estop", []) => Command::Estop,
        ("set_axis_node_id", [id]) => Command::SetAxisNodeId {
            node_id: NodeId::new(*id).unwrap(),
        },
        ("set_axis_requested_state", [state]) => Command::SetAxisRequestedState { state: *state },
        ("set_controller_modes", [control, input]) => Command::SetControllerModes {
            control_mode: *control as i32,
            input_mode: *input as i32,
        },
        ("set_input_pos", [position, velocity, torque]) => Command::SetInputPos {
            position: float(*position),
            velocity_ff: i16::try_from(*velocity as i32).unwrap(),
            torque_ff: i16::try_from(*torque as i32).unwrap(),
        },
        ("set_input_vel", [velocity, torque]) => Command::SetInputVel {
            velocity: float(*velocity),
            torque_ff: float(*torque),
        },
        ("set_input_torque", [torque]) => Command::SetInputTorque {
            torque: float(*torque),
        },
        ("set_limits", [velocity, current]) => Command::SetLimits {
            velocity: float(*velocity),
            current: float(*current),
        },
        ("start_anticogging", []) => Command::StartAnticogging,
        ("set_traj_vel_limit", [velocity]) => Command::SetTrajVelLimit {
            velocity: float(*velocity),
        },
        ("set_traj_accel_limits", [acceleration, deceleration]) => Command::SetTrajAccelLimits {
            acceleration: float(*acceleration),
            deceleration: float(*deceleration),
        },
        ("set_traj_inertia", [inertia]) => Command::SetTrajInertia {
            inertia: float(*inertia),
        },
        ("reboot", []) => Command::Reboot,
        ("clear_errors", []) => Command::ClearErrors,
        ("set_linear_count", [count]) => Command::SetLinearCount(*count as i32),
        ("set_pos_gain", [gain]) => Command::SetPosGain(float(*gain)),
        ("set_vel_gains", [gain, integrator]) => Command::SetVelGains {
            gain: float(*gain),
            integrator_gain: float(*integrator),
        },
        ("query_motor_error", []) => return Message::Request(Query::MotorError),
        ("query_encoder_error", []) => return Message::Request(Query::EncoderError),
        ("query_sensorless_error", []) => return Message::Request(Query::SensorlessError),
        ("query_encoder_estimates", []) => return Message::Request(Query::EncoderEstimates),
        ("query_encoder_count", []) => return Message::Request(Query::EncoderCount),
        ("query_iq", []) => return Message::Request(Query::Iq),
        ("query_sensorless_estimates", []) => return Message::Request(Query::SensorlessEstimates),
        ("query_bus_voltage_current", []) => return Message::Request(Query::BusVoltageCurrent),
        ("query_controller_error", []) => return Message::Request(Query::ControllerError),
        ("query_adc_voltage", [gpio]) => return Message::Request(Query::AdcVoltage(*gpio as u8)),
        ("query_fault_snapshot", [page]) => {
            return Message::Request(Query::FaultSnapshot(*page as u8));
        }
        ("heartbeat", [error, state, motor, encoder, controller]) => {
            return Message::Response(Response::Heartbeat {
                axis_error: *error,
                axis_state: *state as u8,
                motor_flags: *motor as u8,
                encoder_flags: *encoder as u8,
                controller_flags: *controller as u8,
            });
        }
        ("motor_error", [lo, hi]) => {
            return Message::Response(Response::MotorError(u64::from(*lo) | u64::from(*hi) << 32));
        }
        ("encoder_error", [bits]) => return Message::Response(Response::EncoderError(*bits)),
        ("sensorless_error", [bits]) => return Message::Response(Response::SensorlessError(*bits)),
        ("encoder_estimates", [position, velocity]) => {
            return Message::Response(Response::EncoderEstimates {
                position: float(*position),
                velocity: float(*velocity),
            });
        }
        ("encoder_count", [shadow, cpr]) => {
            return Message::Response(Response::EncoderCount {
                shadow_count: *shadow as i32,
                count_in_cpr: *cpr as i32,
            });
        }
        ("iq", [setpoint, measured]) => {
            return Message::Response(Response::Iq {
                setpoint: float(*setpoint),
                measured: float(*measured),
            });
        }
        ("sensorless_estimates", [position, velocity]) => {
            return Message::Response(Response::SensorlessEstimates {
                position: float(*position),
                velocity: float(*velocity),
            });
        }
        ("bus_voltage_current", [voltage, current]) => {
            return Message::Response(Response::BusVoltageCurrent {
                voltage: float(*voltage),
                current: float(*current),
            });
        }
        ("adc_voltage", [voltage]) => {
            return Message::Response(Response::AdcVoltage(float(*voltage)));
        }
        ("controller_error", [bits]) => return Message::Response(Response::ControllerError(*bits)),
        ("fault_snapshot", [page, version, valid, state, word]) => {
            return Message::Response(Response::FaultSnapshot {
                page: *page as u8,
                version: *version as u8,
                valid: *valid as u8,
                axis_state: *state as u8,
                word: *word,
            });
        }
        _ => panic!("invalid message fixture: {tag} {fields:?}"),
    };
    Message::Command(command)
}

// PartialEq 单独使用会忽略零的符号并拒绝相同位模式的 NaN。
fn float_payload_bits(message: Message) -> Option<[u32; 3]> {
    use Message::{Command as Cmd, Response as Resp};

    let (first, second) = match message {
        Cmd(Command::SetInputPos {
            position,
            velocity_ff,
            torque_ff,
        }) => return Some([position.to_bits(), velocity_ff as u32, torque_ff as u32]),
        Cmd(Command::SetInputVel {
            velocity,
            torque_ff,
        }) => (velocity, torque_ff),
        Cmd(Command::SetInputTorque { torque }) => (torque, 0.0),
        Cmd(Command::SetLimits { velocity, current }) => (velocity, current),
        Cmd(Command::SetPosGain(gain)) => (gain, 0.0),
        Cmd(Command::SetVelGains {
            gain,
            integrator_gain,
        }) => (gain, integrator_gain),
        Cmd(Command::SetTrajVelLimit { velocity }) => (velocity, 0.0),
        Cmd(Command::SetTrajAccelLimits {
            acceleration,
            deceleration,
        }) => (acceleration, deceleration),
        Cmd(Command::SetTrajInertia { inertia }) => (inertia, 0.0),
        Resp(
            Response::EncoderEstimates { position, velocity }
            | Response::SensorlessEstimates { position, velocity },
        ) => (position, velocity),
        Resp(Response::Iq { setpoint, measured }) => (setpoint, measured),
        Resp(Response::BusVoltageCurrent { voltage, current }) => (voltage, current),
        Resp(Response::AdcVoltage(voltage)) => (voltage, 0.0),
        _ => return None,
    };
    Some([first.to_bits(), second.to_bits(), 0])
}

fn assert_message(actual: Message, expected: Message, row: &str) {
    use core::mem::discriminant;

    let Some(bits) = float_payload_bits(expected) else {
        assert_eq!(actual, expected, "{row}");
        return;
    };
    match (actual, expected) {
        (Message::Command(actual), Message::Command(expected)) => {
            assert_eq!(discriminant(&actual), discriminant(&expected), "{row}");
        }
        (Message::Response(actual), Message::Response(expected)) => {
            assert_eq!(discriminant(&actual), discriminant(&expected), "{row}");
        }
        _ => panic!("{row}: unexpected message {actual:?}"),
    }
    assert_eq!(float_payload_bits(actual), Some(bits), "{row}");
}

#[test]
fn shared_protocol_vectors() {
    let mut case_count = 0;
    for row in include_str!("../fixtures/fw_v0_5_8.tsv").lines() {
        if row.is_empty() || row.starts_with('#') {
            continue;
        }
        case_count += 1;
        let columns: Vec<_> = row.split('\t').collect();
        let [mode, node, id, frame, dlc, payload, tag, fields] = columns.as_slice() else {
            panic!("invalid vector: {row}");
        };
        let fields: Vec<_> = if *fields == "-" {
            Vec::new()
        } else {
            fields.split(',').map(field_bits).collect()
        };
        let raw_node = unsigned_number(node);
        if *mode == "reject_invalid_node" {
            // 节点构造在编码前完成，帧 ID 与写入的新节点号均不得截断。
            let bad = if *tag == "set_axis_node_id" {
                fields[0]
            } else {
                raw_node
            };
            assert_eq!(
                NodeId::new(bad),
                Err(odrive_can_driver::protocol::EncodeError::InvalidNodeId(bad)),
                "{row}"
            );
            continue;
        }
        let node = NodeId::new(raw_node).unwrap();
        if let Some(field) = mode.strip_prefix("reject_") {
            let message = expected_message(tag, &fields);
            let error = if field == "range" {
                let field = match message {
                    Message::Request(Query::FaultSnapshot(_)) => "page",
                    Message::Command(Command::SetLimits { velocity, .. }) if velocity < 0.0 => {
                        "velocity"
                    }
                    Message::Command(Command::SetLimits { .. }) => "current",
                    _ => panic!("{row}"),
                };
                EncodeError::OutOfRange { field }
            } else {
                EncodeError::NonFinite { field }
            };
            assert_eq!(encode(node, message), Err(error), "{row}");
            continue;
        }
        assert!(matches!(*mode, "both" | "decode"), "{row}");
        let bytes = payload_bytes(payload, row);
        let (input, dlc) = input_frame(id, frame, dlc, &bytes, row);
        let decoded = decode(node, input);
        match *tag {
            "unrelated" => {
                assert_eq!(*mode, "decode", "{row}");
                assert!(fields.is_empty(), "{row}");
                assert_eq!(decoded, Ok(None), "{row}");
            }
            _ if let Some(error) = decode_error(tag, &fields) => {
                assert_eq!(*mode, "decode", "{row}");
                assert_eq!(decoded, Err(error), "{row}");
            }
            _ => {
                let mut expected = expected_message(tag, &fields);
                if *frame == "rtr" {
                    let Message::Request(query) = expected else {
                        panic!("{row}");
                    };
                    expected = Message::RemoteRequest { query, dlc };
                }
                let actual = decoded
                    .unwrap_or_else(|error| panic!("{row}: {error}"))
                    .unwrap_or_else(|| panic!("{row}: expected a decoded message"));
                assert_message(actual, expected, row);
                if *mode == "both" {
                    let encoded = encode(node, expected).unwrap();
                    assert_eq!(encoded.dlc(), dlc, "{row}");
                    assert_eq!(encoded.data(), bytes, "{row}");
                    assert_eq!(encoded.as_ref(), input, "{row}");
                    #[cfg(feature = "embedded-can")]
                    super::assert_native_conversions(&encoded);
                }
            }
        }
    }
    assert!(case_count > 0);
}

#[test]
fn remote_requires_a_query_without_arguments_and_a_classic_dlc() {
    let node = NodeId::new(1).unwrap();
    for query in [Query::AdcVoltage(0), Query::FaultSnapshot(0)] {
        assert_eq!(
            encode(node, Message::RemoteRequest { query, dlc: 8 }),
            Err(EncodeError::InvalidFrameKind)
        );
    }
    let query = Query::ControllerError;
    assert_eq!(
        encode(node, Message::RemoteRequest { query, dlc: 9 }),
        Err(EncodeError::InvalidRemoteDlc(9))
    );
}

#[test]
fn cache_uses_reception_time_per_response_kind() {
    let mut cache = ResponseCache::default();
    let high = Response::MotorError(1 << 63);
    let zero = Response::MotorError(0);
    let time = Instant::from_micros;
    let kind = ResponseKind::MotorError;
    assert_eq!(cache.get(kind), None);
    assert!(cache.record(high, time(0)));
    assert_eq!(cache.get(kind).unwrap().response, high);
    assert!(cache.record(high, time(u64::MAX)));
    assert!(!cache.record(zero, time(u64::MAX - 1)));
    assert_eq!(cache.get(kind).unwrap().response, high);
    assert!(cache.record(zero, time(u64::MAX)));
    assert!(cache.record(Response::ControllerError(1), time(7)));
    assert_eq!(
        cache.get(kind),
        Some(CachedResponse {
            response: zero,
            received_at: time(u64::MAX)
        })
    );
    assert_eq!(
        cache
            .get(ResponseKind::ControllerError)
            .unwrap()
            .received_at,
        time(7)
    );
}
