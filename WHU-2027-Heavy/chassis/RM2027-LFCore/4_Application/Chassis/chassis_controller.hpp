#pragma once

#include "chassis_config.hpp"
#include "alg_pid.h"

namespace chassis_app {

// 所有数组下标为电调 ID - 1。以轮子驱动车身前进为正，转速是电机转子 RPM。
enum class State : uint8_t {
    Idle, Running, Stop, Timeout, Invalid, Offline, MotorFault, CanFault
};

struct Request {
    uint32_t sequence = 0;
    uint32_t received_ms = 0;
    State action = State::Idle;
    uint8_t active = 0;  // 闭环使能与速度分离，0 rpm 也可以主动制动
    bool mix = false;
    int16_t forward = 0, left = 0, yaw = 0;
    int16_t rpm[kWheelCount] = {};
};

// 三个分量均以单个麦轮的转子 RPM 表示。输出为各轮的电机转子 RPM。
void mixWheelRpm(float forward, float left, float yaw, int rpmLimit, int16_t (&rpm)[kWheelCount]);

struct Feedback {
    int16_t rpm[kWheelCount] = {};
    uint8_t temperature[kWheelCount] = {};
    uint8_t error[kWheelCount] = {};
    uint8_t online = 0;
};

struct Output {
    State state = State::Idle;
    uint8_t active = 0;
    int16_t target[kWheelCount] = {};
    int16_t current[kWheelCount] = {};
};

class WheelController {
public:
    void update(const Request& request, const Feedback& fb, uint32_t now);
    void stop(State reason);
    const Output& output() const { return out_; }

private:
    void resetPid(uint8_t index);
    PID speed_[kWheelCount] = {};
    int16_t goal_[kWheelCount] = {};
    uint32_t consumed_ = 0;
    Output out_{};
};

} // namespace chassis_app
