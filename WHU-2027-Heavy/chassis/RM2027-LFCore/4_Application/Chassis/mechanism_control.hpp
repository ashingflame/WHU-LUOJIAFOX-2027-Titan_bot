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
// 扳机送弹的单格定位阶段：Move 走向目标，Pause 到位停顿，Hold 关闭后保持位置。
enum class FeederPhase : uint8_t { Idle, Move, Pause, Hold };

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
    float yaw_relative_deg = 0; // 云台相对车头的 yaw 偏角，+ 为逆时针，底盘跟随用
    int16_t feeder_current = 0;
    bool feeder_done = false;
    float feeder_start_deg = 0, feeder_error_deg = 0;
    uint32_t feeder_elapsed_ms = 0;
    uint32_t feeder_trigger_count = 0; // 扳机累计按下次数，奇偶决定送弹开关
    bool feeder_trigger_on = false;
    uint32_t feeder_slot_count = 0;   // 本次扳机循环已完成的格数
    uint32_t feeder_stall_count = 0;  // 累计堵转停机次数
    bool feeder_holding = false, feeder_stalled = false;
    bool head_power = false; // 云台板 5V 供电使能（PE9 / TIM1_CH1）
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
    bool startFeederSlot(float target_deg);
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
    FeederPhase feeder_phase_ = FeederPhase::Idle;
    uint32_t settle_ms_ = 0, pause_ms_ = 0, stall_ms_ = 0;
    uint32_t stall_count_ = 0;
    bool settle_started_ = false, stall_started_ = false;
    uint32_t imu_ms_ = 0, imu_frames_ = 0;
    bool imu_seen_ = false;
};

} // namespace chassis_app

extern "C" volatile chassis_app::MechanismCommand g_mechanism_cmd;
extern "C" volatile chassis_app::FeederPid g_feeder_pid;
extern "C" volatile int32_t g_feeder_slot_rpm; // 调试用单格定位最大转速，实时生效
// 实测后填入：云台正对车头时 yaw 编码器的累计角（°）。底盘跟随云台用它换算相对角。
extern "C" volatile float g_yaw_forward_deg;
// 云台板 5V 供电调试覆盖：-1 自动（按云台姿态帧），0 强制关，1 强制开。
extern "C" volatile int8_t g_head_power_force;
extern "C" chassis_app::MechanismStatus g_mechanism_status;
