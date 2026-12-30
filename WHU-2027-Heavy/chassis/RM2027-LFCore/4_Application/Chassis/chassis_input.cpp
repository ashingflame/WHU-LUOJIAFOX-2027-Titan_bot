#include "chassis_input.hpp"
#include <cmath>

namespace chassis_app {

void ChassisInput::receiveRadio(const RadioCommand& rc, uint32_t now)
{
    if (rc_seen_ && status_.armed && now - rc_ms_ >= kRcTimeoutMs) { input_fault_ = State::Timeout; }
    // 逐帧检查使能和 N/S 交接，不能让同一批里后到的回中帧掩盖带杆切档。
    if (rc.enabled && status_.armed && !rc.neutral && (!status_.active || rc.mode != status_.rc_mode)) {
        unsafe_entry_ = true;
    }
    ++status_.rc_frames;
    rc_ms_ = now;
    rc_seen_ = true;
    status_.rc_mode = rc.mode;
    status_.ch0 = rc.ch0;
    status_.ch1 = rc.ch1;
    status_.ch2 = rc.ch2;
    status_.ch3 = rc.ch3;
    status_.rc_forward = rc.forward;
    status_.rc_left = rc.left;
    status_.rc_enabled = rc.enabled;
    status_.rc_neutral = rc.neutral;
    if (!rc.enabled) { disabled_ = true; }  // 不能被同一拍后续的使能帧覆盖
}

void ChassisInput::receiveYaw(float relative_deg, uint16_t sequence, uint32_t now)
{
    if (!std::isfinite(relative_deg) || std::fabs(relative_deg) > 360.0f) {
        invalidateYaw();
        return;
    }
    if (yaw_seen_ && status_.active && now - yaw_ms_ >= kYawTimeoutMs) { input_fault_ = State::Timeout; }
    yaw_ms_ = now;
    yaw_seen_ = true;
    ++status_.yaw_frames;
    status_.yaw_sequence = sequence;
    status_.yaw_deg = wrapYawDeg(relative_deg);
}

void ChassisInput::invalidateRadio()
{
    ++status_.rc_errors;
    rc_seen_ = false;
    input_fault_ = State::Invalid;
}

void ChassisInput::invalidateYaw(State reason)
{
    ++status_.yaw_errors;
    yaw_seen_ = false;
    input_fault_ = reason;
}

void ChassisInput::publish(Request next)
{
    next.sequence = current_.sequence + 1U;
    current_ = next;
}

void ChassisInput::stop(State reason)
{
    trajectory_ = {};
    status_.active = status_.armed = false;
    status_.command = {};
    follow_.reset();
    if (current_.action != reason) {
        Request halted{};
        halted.action = reason;
        publish(halted);
    }
}

const Request& ChassisInput::select(uint32_t mode, const Request& debug, const Feedback& fb)
{
    const uint32_t now = HAL_GetTick();
    if (now - rc_ms_ >= kRcTimeoutMs) { rc_seen_ = false; }
    if (now - yaw_ms_ >= kYawTimeoutMs) { yaw_seen_ = false; }
    status_.rc_age_ms = rc_seen_ ? now - rc_ms_ : UINT32_MAX;
    status_.yaw_age_ms = yaw_seen_ ? now - yaw_ms_ : UINT32_MAX;
    if (!rc_seen_) { status_.rc_enabled = status_.rc_neutral = false; }
    status_.measured = (fb.online & 0x0f) == 0x0f ? estimateVelocity(fb) : BodyVelocity{};

    const bool changed = debug.sequence != debug_sequence_;
    debug_sequence_ = debug.sequence;
    const bool disabled = disabled_;
    status_.rc_stop = disabled || unsafe_entry_;
    const State fault = input_fault_;
    disabled_ = false;
    unsafe_entry_ = false;
    input_fault_ = State::Idle;
#if CHASSIS_ENABLE_TIMED_WHEEL_TESTS
    if (isTimedWheelTest(mode)) {
        stepTimedTest(mode, debug, changed, disabled, now);
        return current_;
    }
    trajectory_ = {};
#endif
    if (mode != kRadioFollow && mode != kProbeFollow) {
        if (changed) {
            follow_.reset();
            status_.armed = status_.active = false;
            status_.command = {};
            publish(debug);
        }
        return current_;
    }
    // USB STOP、断开、切换入口和 SWD 停车优先于运动请求。
    if (changed && debug.action != State::Running) {
        stop(debug.action);
        return current_;
    }
    if (fault != State::Idle) {
        stop(fault);
        return current_;
    }

    if (mode == kRadioFollow) {
        stepRadioFollow(status_.rc_stop, now);
        return current_;
    }

    // DAP-LINK 单次调试只提交平移，实际相对角来自云台板。
    if (changed) { status_.armed = true; }
    if (!status_.armed) { return current_; }
    if (disabled || (rc_seen_ && !status_.rc_enabled)) {
        stop(State::Stop);
        return current_;
    }
    if (now - debug.received_ms >= kPulseMs || !yaw_seen_) {
        stop(State::Timeout);
        return current_;
    }
    status_.active = true;
    status_.command = follow_.update(debug.forward * kMecanumMpsPerRpm,
                                     debug.left * kMecanumMpsPerRpm, status_.yaw_deg);
    publishVelocity(status_.command, now, kMaxDebugRpm);
    return current_;
}

void ChassisInput::publishVelocity(const BodyVelocity& command, uint32_t now, int rpmLimit)
{
    Request next{};
    next.action = State::Running;
    next.active = kAllWheels;
    next.received_ms = now;
    FollowController::wheelTargets(command, rpmLimit, next.rpm);
    publish(next);
}

void ChassisInput::onOutput(State state)
{
    // 电机失联、过温、CAN 发送失败时撤销跟随或轨迹，下一拍不重发。
    if (((status_.active || trajectory_.phase) && state != State::Running)
        || (status_.armed && state == State::CanFault)) {
        stop(state);
    }
}

} // namespace chassis_app
