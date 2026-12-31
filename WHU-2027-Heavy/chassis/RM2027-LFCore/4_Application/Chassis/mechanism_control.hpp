#pragma once

#include "chassis_input.hpp"
#include "imu_receiver.hpp"
#include "mechanism_bus.hpp"
#include "mechanism_config.hpp"

namespace chassis_app {

// 正常版双轴上电自动锁位一次。停车或故障后的重启及拨盘动作均需显式 0 -> 1。
struct MechanismCommand {
    uint32_t gimbal_enable; // 0 撤销或取消等待，1 请求使能，实际模式看 status.mode
    int32_t feeder_cdeg;  // M3508 减速箱输出轴相对角，默认 18000 即一槽
    uint32_t feeder_seq;
};

enum class GimbalMode : uint8_t { Off, EncoderHold, Imu };

struct AxisLoop {
    float target_deg = 0, error_deg = 0, rate_rad_s = 0, integral = 0;
    int16_t voltage = 0;
};

struct MechanismStatus {
    MechanismFeedback feedback{};
    GimbalImu imu{};
    AxisLoop yaw{}, pitch{};
    uint32_t tick_ms = 0, rx_lost = 0, tx_failed = 0;
    uint8_t can = 0;
    bool bus_off = false, stop_pending = false;
    bool gimbal_ready = false, feeder_ready = false, stick_ready = false;
    bool boot_hold_pending = false;
    State gimbal_state = State::Idle, feeder_state = State::Idle;
    GimbalMode mode = GimbalMode::Off;
    float feeder_target_deg = 0, feeder_target_rpm = 0;
    int16_t feeder_current = 0;
    bool feeder_done = false;
    float feeder_start_deg = 0, feeder_error_deg = 0;
    uint32_t feeder_elapsed_ms = 0;
    uint32_t feeder_trigger_count = 0; // 扳机累计按下次数，奇偶决定连续送弹开关
    bool feeder_trigger_on = false;
    FeederPid feeder_pid{}; // 本次动作锁存的参数，运行期间改暂存值不影响本次动作
};

class MechanismControl {
public:
    bool init();
    void update(const FollowStatus& radio, bool linkHealthy, bool modeAllowed, uint32_t debugSequence);
private:
    void stopGimbal(State reason);
    void stopFeeder(State reason);
    void stepGimbal(const FollowStatus& radio);
    void stepFeeder();
    void stepTriggerFeeder();
    FDCAN_HandleTypeDef* bus_ = nullptr;
    MechanismBus motors_;
    MechanismStatus status_{};
    PID position_, speed_;
    float yaw_start_ = 0, pitch_start_ = 0;
    uint32_t feeder_ms_ = 0, debug_sequence_ = 0, rc_errors_ = 0;
    uint32_t last_moving_ms_ = 0, progress_ms_ = 0, feeder_timeout_ms_ = 0;
    float progress_error_deg_ = 0;
    uint32_t trigger_count_ = 0;
    bool radio_seen_ = false;
    bool trigger_prev_ = false;
    bool trigger_speed_active_ = false;
};

} // namespace chassis_app

extern "C" volatile chassis_app::MechanismCommand g_mechanism_cmd;
extern "C" volatile chassis_app::FeederPid g_feeder_pid;
extern "C" volatile int16_t g_feeder_current_limit; // 调试用拨弹盘电流限幅，实时生效
extern "C" volatile int32_t g_feeder_trigger_rpm; // 调试用扳机连续送弹目标转速，实时生效
extern "C" chassis_app::MechanismStatus g_mechanism_status;
