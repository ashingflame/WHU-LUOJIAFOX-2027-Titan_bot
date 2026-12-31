#include "mechanism_control.hpp"
#include "fdcan.h"
#include <cmath>

extern "C" {
volatile chassis_app::MechanismCommand g_mechanism_cmd{
    chassis_app::kGimbalBootHold ? 1U : 0U, chassis_app::kFeederStepCdeg, 0};
volatile chassis_app::FeederPid g_feeder_pid = chassis_app::kHeroFeederPid;
volatile int32_t g_feeder_slot_rpm = chassis_app::kFeederSlotRpm;
volatile float g_yaw_forward_deg = 0.0f;
volatile int8_t g_head_power_force = -1;
chassis_app::MechanismStatus g_mechanism_status{};
}

namespace chassis_app {
namespace {
float clamp(float value, float limit)
{
    return value > limit ? limit : value < -limit ? -limit : value;
}

bool motorFault(const AxisFeedback& fb)
{
    return fb.error || fb.temperature >= kStopTemperatureC;
}

bool readFeederGains(const volatile FeederGains& src, FeederGains& gains)
{
    gains = {src.kp, src.ki, src.kd};
    // 拒绝非有限值、负增益和明显越界的调试输入。电流和转速限幅不开放写入。
    return gains.kp > 0 && gains.kp <= 100 && gains.ki >= 0 && gains.ki <= 1 &&
           gains.kd >= 0 && gains.kd <= 20;
}

void initFeederLoop(PID& pid, FeederGains gains, float limit)
{
    constexpr float heroDt = 0.001f;
    pid.init();
    pid.init(gains.kp, gains.ki / heroDt, gains.kd * heroDt, 0,
             gains.ki > 0 ? limit * 0.2f : 0.0f, limit, kDt);
}

// 英雄跟随模式的角度外环用实测角速度做微分反馈。速度环 KI、KD 均为 0。
void regulate(AxisLoop& loop, const GimbalGains& gains, float angle, float gyro, bool yaw)
{
    float error = loop.target_deg - angle;
    if (yaw) { error = wrapYawDeg(error); }
    loop.error_deg = clamp(error, kGimbalMaxErrorDeg);
    loop.integral = clamp(loop.integral + gains.angleKiPerMs * kPeriodMs * loop.error_deg,
                          gains.integralLimit);
    loop.rate_rad_s = clamp(gains.angleKp * loop.error_deg + loop.integral + gains.gyroKd * gyro,
                            kGimbalMaxDps * kRadPerDeg);
    loop.voltage = int16_t(clamp(gains.speedKp * (loop.rate_rad_s - gyro), kGimbalVoltageLimit));
}

// 调试窗口写入的单格转速限制在 ±8000 内，取绝对值。
float feederSlotRpm()
{
    constexpr int32_t kFeederSlotDebugMaxRpm = 8000;
    int32_t rpm = g_feeder_slot_rpm;
    if (rpm > kFeederSlotDebugMaxRpm) { rpm = kFeederSlotDebugMaxRpm; }
    if (rpm < -kFeederSlotDebugMaxRpm) { rpm = -kFeederSlotDebugMaxRpm; }
    return static_cast<float>(rpm < 0 ? -rpm : rpm);
}

float stickRate(int channel, float heroGain)
{
    if (std::abs(channel) <= kRightDeadband) { return 0; }
    // 英雄为每 1 ms 增量，这里换算成度/秒并限制初调速度。
    return clamp(-channel * heroGain * 1000.0f, kGimbalMaxDps);
}
} // namespace

bool MechanismControl::init()
{
    if (!kMechanismsEnabled) { return true; }
    switch (kMechanismCan) {
    case 1: MX_FDCAN1_Init(); break;
    case 2: MX_FDCAN2_Init(); break;
    case 3: MX_FDCAN3_Init(); break;
    }
    bus_ = bspFdcanGetHandle(kMechanismCan);
    if (!bus_ || !motors_.init(bus_)) { return false; }
    bspFdcanInitBus(bus_);
    status_.can = kMechanismCan;
    status_.boot_hold_pending = kGimbalBootHold;
    return true;
}

void MechanismControl::stopGimbal(State reason)
{
    status_.boot_hold_pending = false;
    status_.gimbal_ready = status_.stick_ready = false;
    status_.gimbal_state = reason;
    status_.mode = GimbalMode::Off;
    status_.yaw = status_.pitch = {};
}

void MechanismControl::stopFeeder(State reason)
{
    status_.feeder_ready = false;
    status_.feeder_state = reason;
    status_.feeder_done = false;
    status_.feeder_target_rpm = 0;
    status_.feeder_current = 0;
    status_.feeder_holding = false;
    feeder_phase_ = FeederPhase::Idle;
    settle_started_ = stall_started_ = false;
}

void MechanismControl::stepGimbal(const FollowStatus& radio)
{
    auto& s = status_;
    const uint32_t enable = g_mechanism_cmd.gimbal_enable;
    if (!enable) {
        stopGimbal(State::Stop);
        s.gimbal_ready = true;
        return;
    }
    if (enable != 1) { stopGimbal(State::Invalid); return; }
    if (!s.boot_hold_pending && !s.gimbal_ready && s.mode == GimbalMode::Off) { return; }
    const auto& yaw = s.feedback.yaw;
    const auto& pitch = s.feedback.pitch;
    if (motorFault(yaw) || motorFault(pitch)) { stopGimbal(State::MotorFault); return; }
    // 上电时两台 GM6020 可能分先后开始回传。只有首次等待允许缺反馈。
    if (!yaw.online || !pitch.online) {
        if (!s.boot_hold_pending) { stopGimbal(State::Offline); }
        return;
    }
    // 使能位置只用于下面的行程保护，不作为"云台正对车头"的参考（那个用 g_yaw_forward_deg）。
    if (s.boot_hold_pending || s.gimbal_ready) {
        s.boot_hold_pending = false;
        s.gimbal_ready = false;
        yaw_start_ = yaw.travel_deg;
        pitch_start_ = pitch.travel_deg;
    }
    if (std::fabs(yaw.travel_deg - yaw_start_) > kGimbalTravelLimitDeg ||
        std::fabs(pitch.travel_deg - pitch_start_) > kGimbalTravelLimitDeg) {
        stopGimbal(State::MotorFault);
        return;
    }

    const bool imu = s.imu.valid;
    const GimbalMode next = imu ? GimbalMode::Imu : GimbalMode::EncoderHold;
    const float yawDeg = imu ? wrapYawDeg(s.imu.yaw_deg) : yaw.travel_deg;
    const float pitchDeg = imu ? s.imu.pitch_deg : pitch.travel_deg;
    if (s.mode != next) {
        // 切换时只捕获一次。断联用本地编码器锁位，恢复时不追赶旧的惯性系目标。
        s.yaw = s.pitch = {};
        s.yaw.target_deg = yawDeg;
        s.pitch.target_deg = pitchDeg;
        s.stick_ready = false;
        s.mode = next;
    }
    s.gimbal_state = State::Running;
    if (!imu || !radio.active) {
        s.stick_ready = false;
    } else if (!s.stick_ready) {
        s.stick_ready = std::abs(radio.ch0) <= kRightDeadband && std::abs(radio.ch1) <= kRightDeadband;
    } else {
        const float yawRate = stickRate(radio.ch0, 0.0005f);
        const float pitchRate = stickRate(radio.ch1, 0.0002f);
        if (yawRate != 0) {
            const float error = wrapYawDeg(s.yaw.target_deg + kDt * yawRate - yawDeg);
            s.yaw.target_deg = wrapYawDeg(yawDeg + clamp(error, kGimbalMaxErrorDeg));
        }
        if (pitchRate != 0) {
            const float error = s.pitch.target_deg + kDt * pitchRate - pitchDeg;
            s.pitch.target_deg = clamp(pitchDeg + clamp(error, kGimbalMaxErrorDeg), 90.0f);
        }
    }
    regulate(s.yaw, kYawLoop, yawDeg, imu ? s.imu.yaw_rad_s : yaw.speed_dps * kRadPerDeg, imu);
    regulate(s.pitch, kPitchLoop, pitchDeg, imu ? s.imu.pitch_rad_s : pitch.speed_dps * kRadPerDeg, false);
}

bool MechanismControl::startFeederSlot(float target_deg)
{
    auto& s = status_;
    FeederPid gains{};
    if (!readFeederGains(g_feeder_pid.position, gains.position) ||
        !readFeederGains(g_feeder_pid.speed, gains.speed)) {
        stopFeeder(State::Invalid);
        return false;
    }
    s.feeder_pid = gains;
    initFeederLoop(position_, gains.position, feederSlotRpm());
    initFeederLoop(speed_, gains.speed, DJI_M3508_MAX_COMMAND);
    s.feeder_target_deg = target_deg;
    feeder_ms_ = s.tick_ms;
    settle_started_ = stall_started_ = false;
    feeder_phase_ = FeederPhase::Move;
    return true;
}

void MechanismControl::stepTriggerFeeder()
{
    auto& s = status_;
    const bool on = (trigger_count_ & 1U) != 0U;
    const AxisFeedback& fb = s.feedback.feeder;
    if (!fb.online) { stopFeeder(State::Offline); return; }
    if (motorFault(fb)) { stopFeeder(State::MotorFault); return; }

    if (feeder_phase_ == FeederPhase::Idle) {
        if (!on) {
            // 保留 Timeout/MotorFault/Invalid 终态，避免下一拍被 Stop 覆盖掉现场证据。
            if (s.feeder_state == State::Timeout || s.feeder_state == State::MotorFault ||
                s.feeder_state == State::Invalid) {
                s.feeder_target_rpm = 0;
                s.feeder_current = 0;
            } else {
                stopFeeder(State::Stop);
            }
            s.feeder_ready = true;
            return;
        }
        s.feeder_slot_count = 0;
        s.feeder_stalled = false;
        s.feeder_done = false;
        // 正方向一格：输出轴 180°（拨盘 45°）。位移按每格的实测位置重新起算。
        if (!startFeederSlot(fb.travel_deg + kFeederStepCdeg * 0.01f)) { return; }
    }

    s.feeder_error_deg = s.feeder_target_deg - fb.travel_deg;
    const float error = std::fabs(s.feeder_error_deg);
    const bool inTol = error <= kFeederToleranceDeg;
    const bool settled = inTol && std::abs(int(fb.rpm)) <= kFeederSlotStopRpm;

    if (feeder_phase_ == FeederPhase::Move) {
        if (s.tick_ms - feeder_ms_ >= kFeederSlotTimeoutMs) {
            trigger_count_ = 0;
            stopFeeder(State::Timeout);
            return;
        }
        if (settled) {
            if (!settle_started_) { settle_started_ = true; settle_ms_ = s.tick_ms; }
            if (s.tick_ms - settle_ms_ >= kFeederSettleMs) {
                settle_started_ = false;
                ++s.feeder_slot_count;
                pause_ms_ = s.tick_ms;
                // 扳机已关就停在这一格并保持位置，否则停留后自动走下一格。
                feeder_phase_ = on ? FeederPhase::Pause : FeederPhase::Hold;
            }
        } else {
            settle_started_ = false;
        }
    } else if (feeder_phase_ == FeederPhase::Pause) {
        if (!on) {
            feeder_phase_ = FeederPhase::Hold;
        } else if (s.tick_ms - pause_ms_ >= kFeederSlotPauseMs) {
            if (!startFeederSlot(s.feeder_target_deg + kFeederStepCdeg * 0.01f)) { return; }
        }
    } else if (feeder_phase_ == FeederPhase::Hold && on) {
        if (!startFeederSlot(s.feeder_target_deg + kFeederStepCdeg * 0.01f)) { return; }
    }

    s.feeder_ready = false;
    s.feeder_state = State::Running;
    s.feeder_holding = feeder_phase_ == FeederPhase::Hold;
    s.feeder_elapsed_ms = s.tick_ms - feeder_ms_;
    // 0.01° 指令已按减速箱输出轴给定，只乘 P19 减速比一次。
    // 进入容差后撤掉位置输出：否则默认会一直微调去追 0.05° 的静差，转速抖个不停、永远到不了"停稳"。
    position_.setTarget(inTol ? 0.0f : s.feeder_error_deg * kFeeder.reduction);
    position_.setNow(0);
    position_.timCalculatePeriodElapsedCallback();
    s.feeder_target_rpm = position_.getOut();
    speed_.setTarget(s.feeder_target_rpm);
    speed_.setNow(fb.rpm);
    speed_.timCalculatePeriodElapsedCallback();
    s.feeder_current = int16_t(speed_.getOut());

    if (feeder_phase_ == FeederPhase::Move && s.tick_ms - feeder_ms_ >= kFeederStallGraceMs) {
        const bool stalledNow = std::abs(int(fb.rpm)) < kFeederStallRpm &&
                                std::abs(int(s.feeder_current)) >= kFeederStallCurrent;
        if (!stalledNow) {
            stall_started_ = false;
        } else if (!stall_started_) {
            stall_started_ = true;
            stall_ms_ = s.tick_ms;
        } else if (s.tick_ms - stall_ms_ >= kFeederStallMs) {
            ++stall_count_;
            trigger_count_ = 0; // 关掉扳机，需再按一次才重新起转
            stopFeeder(State::MotorFault);
            s.feeder_stalled = true;
        }
    }
}

void MechanismControl::stepFeeder()
{
    auto& s = status_;
    const uint32_t seq = g_mechanism_cmd.feeder_seq;
    if (!seq) {
        stepTriggerFeeder();
        return;
    }
    // 手动位置指令优先；同时清掉扳机计数，避免退出后意外启动。
    trigger_count_ = 0;
    if (seq != 1) { stopFeeder(State::Invalid); return; }
    if (!s.feeder_ready && s.feeder_state != State::Running) { return; }
    const AxisFeedback& fb = s.feedback.feeder;
    if (!fb.online) { stopFeeder(State::Offline); return; }
    if (motorFault(fb)) { stopFeeder(State::MotorFault); return; }
    if (s.feeder_ready) {
        const int32_t target = g_mechanism_cmd.feeder_cdeg;
        FeederPid gains{};
        if (!target || target < -kFeederStepCdeg || target > kFeederStepCdeg ||
            !readFeederGains(g_feeder_pid.position, gains.position) ||
            !readFeederGains(g_feeder_pid.speed, gains.speed) ||
            g_mechanism_cmd.feeder_seq != seq) { stopFeeder(State::Invalid); return; }
        s.feeder_ready = false;
        feeder_ms_ = last_moving_ms_ = progress_ms_ = s.tick_ms;
        // 原来的 ±10° 小角度调试继续使用 1 s 保护，半圈在 200 转子 RPM 下至少需要 2.88 s。
        feeder_timeout_ms_ = std::abs(target) <= 1000 ? 1000U : kFeederTimeoutMs;
        s.feeder_start_deg = fb.travel_deg;
        s.feeder_target_deg = s.feeder_start_deg + target * 0.01f;
        progress_error_deg_ = std::abs(target) * 0.01f;
        s.feeder_state = State::Running;
        s.feeder_pid = gains;
        initFeederLoop(position_, gains.position, kFeederMaxRpm);
        initFeederLoop(speed_, gains.speed, DJI_M3508_MAX_COMMAND);
    }
    s.feeder_elapsed_ms = s.tick_ms - feeder_ms_;
    s.feeder_error_deg = s.feeder_target_deg - fb.travel_deg;
    const float error = std::fabs(s.feeder_error_deg);
    if (s.feeder_elapsed_ms >= feeder_timeout_ms_) { stopFeeder(State::Timeout); return; }
    if (error > kFeederToleranceDeg || std::abs(int(fb.rpm)) > kFeederStopRpm) {
        last_moving_ms_ = s.tick_ms;
    } else if (s.tick_ms - last_moving_ms_ >= kFeederSettleMs) {
        stopFeeder(State::Stop);
        s.feeder_done = true;
        return;
    }
    // 未接近目标时检查反馈进展，避免卡住后持续顶到总超时。
    if (s.tick_ms - progress_ms_ >= kFeederProgressMs) {
        if (error > 1.0f && progress_error_deg_ - error < 0.5f) {
            stopFeeder(State::MotorFault);
            return;
        }
        progress_ms_ = s.tick_ms;
        progress_error_deg_ = error;
    }
    // 0.01° 指令已按减速箱输出轴给定，只乘 P19 减速比一次，不再乘 88/22。
    const float rotorError = s.feeder_error_deg * kFeeder.reduction;
    position_.setTarget(rotorError);
    position_.setNow(0);
    position_.timCalculatePeriodElapsedCallback();
    s.feeder_target_rpm = position_.getOut();
    speed_.setTarget(s.feeder_target_rpm);
    speed_.setNow(fb.rpm);
    speed_.timCalculatePeriodElapsedCallback();
    s.feeder_current = int16_t(speed_.getOut());
}

void MechanismControl::update(const FollowStatus& radio, bool linkHealthy, bool modeAllowed,
                              uint32_t debugSequence)
{
    if (!bus_) { return; }
    auto& s = status_;
    const uint32_t previous = s.tick_ms;
    s.tick_ms = HAL_GetTick();
    s.feedback = motors_.feedback();
    // 云台相对车头的偏角 = yaw 编码器累计角 - 机械对正标定值，底盘跟随云台时用它做 PID 输入。
    s.yaw_relative_deg = wrapYawDeg(s.feedback.yaw.travel_deg - g_yaw_forward_deg);
    // 等待电机时仍可观察 IMU。首次锁位这一拍清掉旧姿态及半组帧，等下一组完整数据。
    const bool firstLock = s.boot_hold_pending && s.feedback.yaw.online && s.feedback.pitch.online;
    s.imu = readImu(linkHealthy && !firstLock);
    // 云台板 5V 供电：收到新的完整姿态组即上电，断流超过 kHeadPowerHoldMs 断电。
    if (s.imu.frames != imu_frames_) {
        imu_frames_ = s.imu.frames;
        imu_ms_ = s.tick_ms;
        imu_seen_ = true;
    }
    const bool headLinked = imu_seen_ && (s.tick_ms - imu_ms_) < kHeadPowerHoldMs;
    const int8_t powerForce = g_head_power_force;
    s.head_power = powerForce > 0 ? true : (powerForce == 0 ? false : headLinked);
    BspFdcanStats stats{};
    const bool healthy = bspFdcanGetStats(bus_, &stats) && !stats.bus_off && !stats.recovering
                      && stats.rx_lost == s.rx_lost;
    s.rx_lost = stats.rx_lost;
    s.bus_off = stats.bus_off;
    s.tx_failed = stats.tx_failed;
    if (kCan2MonitorOnly) {
        g_mechanism_status = s;
        return;
    }
    // 上电锁位不依赖遥控。接入后，0 档、坏帧或失联均优先撤销输出。
    const bool radioPresent = radio.rc_age_ms != UINT32_MAX;
    const bool interrupted = debug_sequence_ != debugSequence || rc_errors_ != radio.rc_errors || radio.rc_stop
                             || (radioPresent && !radio.rc_enabled) || (radio_seen_ && !radioPresent);
    radio_seen_ = radioPresent;
    debug_sequence_ = debugSequence;
    rc_errors_ = radio.rc_errors;
    State fault = State::Idle;
    if (!healthy || s.stop_pending) { fault = State::CanFault; }
    else if (!modeAllowed || interrupted) { fault = State::Stop; }
    else if (s.tick_ms - previous > kFeedbackTimeoutMs &&
             (s.mode != GimbalMode::Off || s.feeder_state == State::Running)) { fault = State::Timeout; }
    if (fault != State::Idle) {
        trigger_count_ = 0;
        stopGimbal(fault);
        stopFeeder(fault);
    } else {
        stepGimbal(radio);
        stepFeeder();
    }
    // 扳机只在正常跟随且遥控有效时计数，每按一次加 1，奇偶作为开关。
    const bool triggerPressed = radioPresent && radio.rc_trigger;
    if (!triggerPressed) {
        trigger_prev_ = false;
    } else if (!trigger_prev_) {
        trigger_prev_ = true;
        if (fault == State::Idle) { ++trigger_count_; }
    }
    s.feeder_trigger_count = trigger_count_;
    s.feeder_trigger_on = (trigger_count_ & 1U) != 0U;
    s.feeder_stall_count = stall_count_;
    if (!motors_.transmit(s.feeder_state == State::Running, s.feeder_current,
                          s.mode != GimbalMode::Off, s.yaw.voltage, s.pitch.voltage)) {
        stopGimbal(State::CanFault);
        stopFeeder(State::CanFault);
        motors_.transmit(false, 0, false, 0, 0);
    }
    s.stop_pending = s.mode == GimbalMode::Off && s.feeder_state != State::Running && motors_.stopPending();
    g_mechanism_status = s;
}

} // namespace chassis_app
