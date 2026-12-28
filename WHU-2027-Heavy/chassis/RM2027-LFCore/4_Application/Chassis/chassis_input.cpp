#include "chassis_input.hpp"
#include <cmath>

namespace chassis_app {

void ChassisInput::receiveRadio(const RadioCommand& rc, uint32_t now)
{
    if (rc_seen_ && status_.active && now - rc_ms_ >= kRcTimeoutMs) { input_fault_ = State::Timeout; }
    rc_ms_ = now;
    rc_seen_ = true;
    status_.rc_mode = rc.mode;
    status_.ch2 = rc.ch2;
    status_.ch3 = rc.ch3;
    status_.rc_forward = rc.forward;
    status_.rc_left = rc.left;
    status_.rc_enabled = rc.enabled;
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
    status_.yaw_sequence = sequence;
    status_.yaw_deg = wrapYawDeg(relative_deg);
}

void ChassisInput::invalidateRadio()
{
    rc_seen_ = false;
    input_fault_ = State::Invalid;
}

void ChassisInput::invalidateYaw(State reason)
{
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
    if (!rc_seen_) { status_.rc_enabled = false; }
    status_.measured = (fb.online & 0x0f) == 0x0f ? estimateVelocity(fb) : BodyVelocity{};

    const bool changed = debug.sequence != debug_sequence_;
    debug_sequence_ = debug.sequence;
    const bool disabled = disabled_;
    const State fault = input_fault_;
    disabled_ = false;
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

    float vx, vy;
    if (mode == kRadioFollow) {
        const bool centered = status_.rc_forward == 0 && status_.rc_left == 0;
        if (disabled) {
            stop(State::Stop);
            status_.armed = rc_seen_ && !status_.rc_enabled && centered;
            return current_;
        }
        if (!status_.armed) { return current_; }
        if (!rc_seen_) {
            stop(State::Timeout);
            return current_;
        }
        if (!status_.rc_enabled) { return current_; }
        if (!status_.active && !centered) {
            stop(State::Stop);
            return current_;
        }
        // 英雄的一阶平滑在云台板执行。重装遥控直连，移到本板每 2 ms 更新。
        const auto filter = [](float previous, float stick, float tau) {
            if (stick == 0) { return 0.0f; } // 回中交给轮速斜坡减速，清除低通尾迹
            return (tau * previous + kDt * stick * kRcMaxMps) / (tau + kDt);
        };
        vx = filter(status_.command.vx_mps, status_.rc_forward, kRcFilterX);
        vy = filter(status_.command.vy_mps, status_.rc_left, kRcFilterY);
    } else {
        // DAP-LINK 单次调试只提交平移，实际相对角来自云台板。
        if (changed) { status_.armed = true; }
        if (!status_.armed) { return current_; }
        if (disabled || (rc_seen_ && !status_.rc_enabled)) {
            stop(State::Stop);
            return current_;
        }
        if (now - debug.received_ms >= kPulseMs) {
            stop(State::Timeout);
            return current_;
        }
        vx = debug.forward * kMecanumMpsPerRpm;
        vy = debug.left * kMecanumMpsPerRpm;
    }

    if (!yaw_seen_) {
        stop(State::Timeout);
        return current_;
    }
    status_.active = true;
    status_.command = follow_.update(vx, vy, status_.yaw_deg);
    publishVelocity(status_.command, now, mode == kRadioFollow ? kMaxRcRpm : kMaxDebugRpm);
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
