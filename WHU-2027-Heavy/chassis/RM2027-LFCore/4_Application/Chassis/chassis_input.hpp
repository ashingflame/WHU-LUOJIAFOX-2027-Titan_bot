#pragma once
#include "chassis_follow.hpp"

namespace chassis_app {

constexpr uint32_t kRadioFollow = 3;
constexpr uint32_t kProbeFollow = 4;

struct RadioCommand {
    float forward = 0, left = 0;  // 归一化到 [-1, 1]，已过死区
    int16_t ch2 = 0, ch3 = 0;
    uint8_t mode = 0;
    bool enabled = false;
};

struct FollowStatus {
    uint8_t yaw_can = kYawCan, rc_mode = 0;
    int16_t ch2 = 0, ch3 = 0;
    uint16_t yaw_sequence = 0;
    bool armed = false, active = false, rc_enabled = false;
    uint32_t rc_age_ms = UINT32_MAX, yaw_age_ms = UINT32_MAX;
    float rc_forward = 0, rc_left = 0, yaw_deg = 0;
    BodyVelocity command{}, measured{};
};

// 所有解包和状态变更均在 2 ms 控制任务内进行。
class ChassisInput {
public:
    void receiveRadio(const RadioCommand& rc, uint32_t now);
    void receiveYaw(float relative_deg, uint16_t sequence, uint32_t now);
    void invalidateRadio();
    void invalidateYaw(State reason = State::Invalid);
    const Request& select(uint32_t mode, const Request& debug, const Feedback& fb);
    void onOutput(State state);
    const FollowStatus& status() const { return status_; }

private:
    void publish(Request next);
    void stop(State reason);
    FollowController follow_{};
    FollowStatus status_{};
    Request current_{};
    uint32_t debug_sequence_ = 0;
    uint32_t rc_ms_ = 0, yaw_ms_ = 0;
    bool rc_seen_ = false, yaw_seen_ = false;
    bool disabled_ = false;
    State input_fault_ = State::Idle;
};

bool initChassisIo();
void pollChassisIo(ChassisInput& input);

} // namespace chassis_app
