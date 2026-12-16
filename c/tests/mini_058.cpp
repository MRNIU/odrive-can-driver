// Copyright The odrive-can-driver Contributors

/**
 * @file
 * @brief 用 ssXue 固件的 CANSimple 实现对测 C API。仅使用固件自带的宿主轴模型，不接物理设备。
 */

#include <odrive_can_driver/fw_v0_5_8.h>
#include "can_simple.hpp"
#include "odrive_main.h"
#include <cassert>
#include <cstring>
#include <vector>

struct Bus final : CanBusBase {
    CanSubscription sub;
    on_can_message_cb_t receive{};
    void *context{};
    std::vector<odrive_can_v058_message_t> replies;

    bool subscribe(const MsgIdFilterSpecs &, on_can_message_cb_t callback, void *ctx, CanSubscription **handle) override
    {
        *handle = &sub;
        receive = callback;
        context = ctx;
        return true;
    }

    bool unsubscribe(CanSubscription *) override { return true; }

    bool send_message(const can_Message_t &frame) override
    {
        assert(!critical_depth && !frame.rtr && !frame.isExt && frame.len == 8);
        odrive_can_frame_view_t view{ODRIVE_CAN_ID_STANDARD, frame.id, ODRIVE_CAN_FRAME_DATA, frame.buf,
                                     frame.len, frame.len};
        odrive_can_v058_message_t message{};
        assert(odrive_can_v058_decode(1, &view, &message, nullptr) == ODRIVE_CAN_CODEC_OK);
        replies.push_back(message);
        return true;
    }

    void send(const odrive_can_v058_message_t &message)
    {
        odrive_can_frame_t encoded{};
        assert(odrive_can_v058_encode(1, &message, &encoded, nullptr) == ODRIVE_CAN_CODEC_OK);
        can_Message_t frame{};
        frame.id = encoded.id;
        frame.rtr = encoded.kind == ODRIVE_CAN_FRAME_REMOTE;
        frame.len = encoded.dlc;
        std::memcpy(frame.buf, encoded.data, sizeof(frame.buf));
        receive(context, frame);
    }

    odrive_can_v058_message_t query(odrive_can_v058_kind_t kind, uint8_t argument = 0, bool remote = false)
    {
        replies.clear();
        odrive_can_v058_message_t message{};
        message.kind = remote ? ODRIVE_CAN_V058_REMOTE_REQUEST : ODRIVE_CAN_V058_REQUEST;
        message.value.request = {kind, argument, 8};
        send(message);
        assert(replies.size() == 1 && replies.front().kind == kind);
        return replies.front();
    }
};

int main()
{
    Bus bus;
    CANSimple server(&bus);
    auto &axis = axes[0];
    axis.config_.can.strict_watchdog = true;
    axis.config_.can.heartbeat_rate_ms = 10;
    axis.config_.can.encoder_rate_ms = 10;
    assert(server.init());

    axis.motor_.error_ = (UINT64_C(1) << 63) | (UINT64_C(1) << 34) | 17;
    axis.encoder_.error_ = 0x80000001;
    axis.controller_.trajectory_done_ = true;
    axis.encoder_.pos_estimate_ = 1.25f;
    axis.encoder_.vel_estimate_ = -3.5f;
    now_ms = 10;
    server.service_stack();
    assert(bus.replies.size() == 2);
    assert(bus.replies[0].kind == ODRIVE_CAN_V058_HEARTBEAT);
    const auto &hb = bus.replies[0].value.heartbeat;
    assert(hb.axis_state == ODRIVE_CAN_V058_AXIS_IDLE && hb.motor_flags && hb.encoder_flags);
    assert(hb.controller_flags == ODRIVE_CAN_V058_TRAJECTORY_DONE);
    assert(bus.replies[1].kind == ODRIVE_CAN_V058_ENCODER_ESTIMATES);
    assert(bus.replies[1].value.encoder_estimates.position == 1.25f);
    assert(bus.replies[1].value.encoder_estimates.velocity == -3.5f);

    vbus_voltage = 48.5f;
    ibus_ = -2.25f;
    axis.controller_.error_ = 0x80000002;
    for (bool remote : {false, true}) {
        assert(bus.query(ODRIVE_CAN_V058_CONTROLLER_ERROR, 0, remote).value.controller_error == axis.controller_.error_);
        assert(bus.query(ODRIVE_CAN_V058_MOTOR_ERROR, 0, remote).value.motor_error == axis.motor_.error_);
        assert(bus.query(ODRIVE_CAN_V058_ENCODER_ERROR, 0, remote).value.encoder_error == axis.encoder_.error_);
        auto vi = bus.query(ODRIVE_CAN_V058_BUS_VOLTAGE_CURRENT, 0, remote).value.bus;
        assert(vi.voltage == vbus_voltage && vi.current == ibus_);
    }
    axis.fault_snapshot_.valid = 1;
    axis.fault_snapshot_.motor_error = axis.motor_.error_;
    auto page = bus.query(ODRIVE_CAN_V058_FAULT_SNAPSHOT, 6).value.snapshot;
    assert(page.valid && page.version == 1 && page.page == 6 && page.word == 0x80000004);
    assert(!axis.watchdog_feeds);

    odrive_can_v058_message_t command{};
    command.kind = ODRIVE_CAN_V058_SET_LIMITS;
    command.value.limits = {2.5f, 12.0f};
    bus.send(command);
    assert(axis.controller_.config_.vel_limit == 2.5f && axis.motor_.config_.current_lim == 12);
    assert(!axis.watchdog_feeds);
    command.kind = ODRIVE_CAN_V058_SET_INPUT_VEL;
    command.value.set_input_vel = {-10.0f, 0.25f};
    bus.send(command);
    assert(axis.controller_.input_vel_ == -10 && axis.controller_.input_torque_ == 0.25f);
    assert(axis.watchdog_feeds == 1 && axis.can_.has_control && axis.can_.last_control_ms == now_ms);
    command.kind = ODRIVE_CAN_V058_SET_AXIS_REQUESTED_STATE;
    command.value.requested_state = ODRIVE_CAN_V058_AXIS_CLOSED_LOOP;
    bus.send(command);
    assert(axis.requested_state_ == Axis::AXIS_STATE_CLOSED_LOOP_CONTROL);
    assert(axis.watchdog_feeds == 1);
}
