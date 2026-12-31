#pragma once
#include "chassis_follow.hpp"

namespace chassis_app {

constexpr uint32_t kRadioFollow = 3;
constexpr uint32_t kProbeFollow = 4;

#if CHASSIS_ENABLE_TIMED_WHEEL_TESTS
constexpr uint32_t kProbeTrajectory = 5;
constexpr uint32_t kProbeEqualWheelSpeed = 6;

constexpr bool isTimedWheelTest(uint32_t mode)
{
    return mode == kProbeTrajectory || mode == kProbeEqualWheelSpeed;
}
#else
// 旧的探针命令按无效模式停车，不能触发运动。
constexpr bool isTimedWheelTest(uint32_t) { return false; }
#endif

// 保留 EmberProbe 观察字段，未编入定时测试时始终为零。
struct TrajectoryStatus {
    uint32_t elapsed_ms = 0;
    uint8_t cycle = 0;  // 运行时 1~3
    uint8_t phase = 0;  // 0 停止，1 前进，2 左移，3 逆时针
};

struct RadioCommand {
    float forward = 0, left = 0;  // 归一化到 [-1, 1]，已过死区
    float dial = 0;               // VT13 拨轮，归一化到 [-1, 1]，已过死区，正负双向
    int16_t ch0 = 0, ch1 = 0, ch2 = 0, ch3 = 0;
    uint8_t mode = 0;
    bool enabled = false, neutral = false;
    bool trigger = false;         // VT13 扳机键，1 = 按下
};

struct FollowStatus {
    uint8_t yaw_can = kYawCan, rc_mode = 0;
    int16_t ch2 = 0, ch3 = 0;
    uint16_t yaw_sequence = 0;
    bool armed = false, active = false, rc_enabled = false, rc_neutral = false;
    bool rc_trigger = false;
    uint32_t rc_age_ms = UINT32_MAX, yaw_age_ms = UINT32_MAX;
    float rc_forward = 0, rc_left = 0, rc_dial = 0, yaw_deg = 0;
    BodyVelocity command{}, measured{};
    // 累计有效输入和异常事件，含串口恢复和板间总线故障。
    uint32_t rc_frames = 0, rc_errors = 0;
    uint32_t yaw_frames = 0, yaw_errors = 0;
    int16_t ch0 = 0, ch1 = 0; // VT13 右杆，仅供已使能的机构任务使用
    bool rc_stop = false; // 本批有停车或不安全切档，不能由后续正常帧抵消
};

// 所有解包和状态变更均在 2 ms 控制任务内进行。
class ChassisInput {
public:
    void receiveRadio(const RadioCommand& rc, uint32_t now);
    void receiveYaw(float relative_deg, uint16_t sequence, uint32_t now);
    void invalidateRadio();
    void invalidateYaw();
    const Request& select(uint32_t mode, const Request& debug, const Feedback& fb);
    void onOutput(State state);
    const FollowStatus& status() const { return status_; }
    const TrajectoryStatus& trajectory() const { return trajectory_; }

private:
    void publish(Request next);
    void publishVelocity(const BodyVelocity& command, uint32_t now, int rpmLimit);
    void stepRadioFollow(bool stopRequested, uint32_t now);
#if CHASSIS_ENABLE_TIMED_WHEEL_TESTS
    void stepTimedTest(uint32_t mode, const Request& debug, bool changed, bool disabled, uint32_t now);
    bool trajectory_has_radio_ = false;
#endif
    void stop(State reason);
    FollowController follow_{};
    FollowStatus status_{};
    TrajectoryStatus trajectory_{};
    Request current_{};
    uint32_t debug_sequence_ = 0;
    uint32_t rc_ms_ = 0, yaw_ms_ = 0;
    bool rc_seen_ = false, yaw_seen_ = false;
    bool disabled_ = false, unsafe_entry_ = false;
    State input_fault_ = State::Idle;
};

bool initChassisIo();
bool pollChassisIo(ChassisInput& input);

} // namespace chassis_app

// 调试用 VT13 平移杆量系数：乘在 [-1, 1] 归一化杆量上，实时生效，默认 1。
extern "C" volatile float g_follow_scale;
// 调试用 VT13 拨轮满偏对应的车体角速度（rad/s），实时生效，默认 1.0。
extern "C" volatile float g_dial_yaw_rate;
