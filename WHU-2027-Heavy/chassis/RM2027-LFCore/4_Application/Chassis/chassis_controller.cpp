#include "chassis_controller.hpp"
#include <cmath>

namespace chassis_app {

void mixWheelRpm(float forward, float left, float yaw, int rpmLimit, int16_t (&rpm)[kWheelCount])
{
    // 四角按英雄 ID 顺序。右全向轮 ID 5 的 y 为负，左全向轮 ID 6 的 y 为正。
    // v_x = vx - wz * y。轴线后移只改变滚子自由方向的 v_y = vy + wz * x。
    const float omniForward = kOmniForwardRatio * forward;
    const float omniYaw = kOmniYawRatio * yaw;
    const float mixed[kWheelCount] = {
        forward + left + yaw, forward - left - yaw,
        forward + left - yaw, forward - left + yaw,
        omniForward + omniYaw, omniForward - omniYaw
    };
    float peak = rpmLimit;
    for (float value : mixed) {
        if (basic_math::abs(value) > peak) { peak = basic_math::abs(value); }
    }
    const float scale = rpmLimit / peak;
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        rpm[i] = static_cast<int16_t>(std::lround(mixed[i] * scale));
    }
}

void WheelController::resetPid(uint8_t i)
{
    const SpeedGains& gain = (i < 4) ? kMecanumGains : kOmniGains;
    // 无参 init 清历史，有参 init 仅设置参数。每轮保留自己的 PreTarget。
    speed_[i].init();
    speed_[i].init(gain.kp, gain.ki, gain.kd, gain.kf,
                   gain.i_max, kMaxCurrentRaw, kDt);
}

void WheelController::stop(State reason)
{
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        if (out_.active & (1U << i)) { resetPid(i); }
    }
    out_ = {};
    out_.state = reason;
}

void WheelController::update(const Request& request, const Feedback& fb, uint32_t now)
{
    if (request.sequence != consumed_) {
        consumed_ = request.sequence;
        if (request.action != State::Running) {
            stop(request.action);
            return;
        }
        if (request.mix) {
            mixWheelRpm(request.forward, request.left, request.yaw, kMaxDebugRpm, goal_);
        }
        for (uint8_t i = 0; i < kWheelCount; ++i) {
            if (!request.mix) { goal_[i] = request.rpm[i]; }
            if ((out_.active ^ request.active) & (1U << i)) {
                resetPid(i);
                out_.target[i] = 0;
                out_.current[i] = 0;
            }
        }
        out_.active = request.active;
        out_.state = State::Running;
    }

    // 失联/超时后不重播旧指令。单轮点动只要求被选轮在线。
    if (!out_.active) { return; }
    if (now - request.received_ms >= kPulseMs) {
        stop(State::Timeout);
        return;
    }
    if ((fb.online & out_.active) != out_.active) {
        stop(State::Offline);
        return;
    }
    // 沿同一比例逼近目标，保持混控比例，避免中轮在加速段先跑满。
    int peak = kMaxStepRpm;
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        const int delta = basic_math::abs(goal_[i] - out_.target[i]);
        if (delta > peak) { peak = delta; }
    }
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        if (!(out_.active & (1U << i))) { continue; }
        if (fb.error[i] || fb.temperature[i] >= kStopTemperatureC) {
            stop(State::MotorFault);
            return;
        }
        const int delta = goal_[i] - out_.target[i];
        out_.target[i] += (delta * kMaxStepRpm + basic_math::sign(delta) * (peak / 2)) / peak;
        speed_[i].setTarget(out_.target[i]);
        speed_[i].setNow(fb.rpm[i]);
        speed_[i].timCalculatePeriodElapsedCallback();
        out_.current[i] = static_cast<int16_t>(speed_[i].getOut());
    }
}

} // namespace chassis_app
