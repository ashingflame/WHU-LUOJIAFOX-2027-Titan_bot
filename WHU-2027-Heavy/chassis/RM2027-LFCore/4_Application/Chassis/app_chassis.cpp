#include "app_chassis.h"
#include "chassis_bus.hpp"
#include "mechanism_control.hpp"
#include "gimbal_link.hpp"
#include "wheel_debug.hpp"
#include "fdcan.h"
#include "FreeRTOS.h"
#include "task.h"

using namespace chassis_app;

extern "C" {
WheelStatus g_wheel_status{};
volatile float g_follow_scale = 0.5f;
volatile float g_dial_yaw_rate = 1.0f;
}

namespace {
WheelBus wheels;
WheelController controller;
DebugInput input;
ChassisInput drive;
MechanismControl mechanisms;
FDCAN_HandleTypeDef* bus = nullptr;

// 英雄的纵横向一阶滤波移到直连 VT13 的底盘板。回中后由轮速斜坡减速。
float filterTranslation(float previous, float axis, float tau)
{
    if (axis == 0) { return 0.0f; }
    return (tau * previous + kDt * axis * kRcMaxMps) / (tau + kDt);
}

// 调试窗口写入的杆量系数：NaN 回退默认，负数按 0，上限 kMaxFollowScale。
float followScale()
{
    constexpr float kMaxFollowScale = 3.0f;
    const float scale = g_follow_scale;
    if (scale != scale) { return 1.0f; }
    if (scale < 0.0f) { return 0.0f; }
    return scale > kMaxFollowScale ? kMaxFollowScale : scale;
}

// 拨轮归一化量直接作为车体角速度，正负双向，限制在跟随环的角速度上限内。
// 实车拨轮正拨时车体应顺时针，与车体逆时针为正相反，这里取负号。
float dialYawRate(float dial)
{
    float scale = g_dial_yaw_rate;
    if (scale != scale) { scale = 1.0f; }  // NaN 回退默认
    if (scale < 0.0f) { scale = -scale; }
    if (scale > kFollowMaxYawRate) { scale = kFollowMaxYawRate; }
    const float rate = -dial * scale;
    return rate > kFollowMaxYawRate ? kFollowMaxYawRate
         : (rate < -kFollowMaxYawRate ? -kFollowMaxYawRate : rate);
}
} // namespace

// Control_Task 每 2 ms 调用。VT13 提供平移和使能；板间相对 YAW 只补充旋转，缺省时不转向。
void chassis_app::ChassisInput::stepRadioFollow(bool stopRequested, uint32_t now)
{
    if (stopRequested) {
        stop(State::Stop);
        status_.armed = rc_seen_ && !status_.rc_enabled && status_.rc_neutral;
        return;
    }
    if (!status_.armed) { return; }
    if (!rc_seen_) {
        stop(State::Timeout);
        return;
    }
    if (!status_.rc_enabled) { return; }

    const float scale = followScale();
    const float vx = filterTranslation(status_.command.vx_mps, status_.rc_forward * scale, kRcFilterX);
    const float vy = filterTranslation(status_.command.vy_mps, status_.rc_left * scale, kRcFilterY);
    // 转向来源优先级：板间 0x301 相对角 > 云台 IMU 闭环时的 yaw 编码器相对角 > VT13 拨轮直给角速度。
    // 云台没进入 IMU 模式（未装头或未使能）时用拨轮，正负双向。
    const bool imuFollow = g_mechanism_status.mode == GimbalMode::Imu;
    const float yawDeg = yaw_seen_ ? status_.yaw_deg : g_mechanism_status.yaw_relative_deg;
    status_.command = follow_.update(vx, vy, yawDeg);
    if (!yaw_seen_ && !imuFollow) { status_.command.wz_rad_s = dialYawRate(status_.rc_dial); }
    status_.active = true;
    publishVelocity(status_.command, now, kMaxRcRpm);
}

#if CHASSIS_ENABLE_TIMED_WHEEL_TESTS
namespace {
// 架空验向。车体坐标系，平移 m/s，俯视逆时针为正，角速度 rad/s。
constexpr uint32_t kPhaseMs = 10000;
constexpr uint32_t kCycles = 3;
constexpr BodyVelocity kTestPath[] = {
    {0.10f, 0, 0},              // 前进
    {0, 0.10f, 0},              // 左移
    {0, 0, 0.15707963f},        // 逆时针 9°/s
};
constexpr uint32_t kPhases = sizeof(kTestPath) / sizeof(kTestPath[0]);
constexpr uint32_t kDurationMs = kCycles * kPhases * kPhaseMs;

// 模式 6 只用于架空比对轮轴转速。轮径不同，六轮同转速时轮缘线速度不同。
constexpr uint32_t kEqualWheelDurationMs = 10000;
constexpr float kEqualWheelRpm = 40.0f;
constexpr int kEqualMecanumRotorRpm = static_cast<int>(kEqualWheelRpm * kMecanumReduction + 0.5f);
constexpr int kEqualOmniRotorRpm = static_cast<int>(kEqualWheelRpm * kOmniReduction + 0.5f);
static_assert(kEqualMecanumRotorRpm > 0 && kEqualMecanumRotorRpm <= kMaxDebugRpm &&
              kEqualOmniRotorRpm > 0 && kEqualOmniRotorRpm <= kMaxDebugRpm, "Wheel test out of range");

} // namespace

// 模式 5、6 均由 seq 从 0 写到 1 启动，写 0 中止。全程不依赖云台。
void chassis_app::ChassisInput::stepTimedTest(uint32_t mode, const Request& debug,
                                             bool changed, bool disabled, uint32_t now)
{
    if (changed && debug.action != State::Running) {
        stop(debug.action);
        return;
    }
    if (!changed && !trajectory_.phase) {
        return;  // 结束或故障后，保留的 seq=1 不能重启
    }

    // 可不接 VT13；如果已接入，尊重停车档和失联保护。
    if (disabled || (rc_seen_ && !status_.rc_enabled)) {
        stop(State::Stop);
        return;
    }
    if (!changed && ((trajectory_has_radio_ && !rc_seen_) || now - current_.received_ms >= kPulseMs)) {
        stop(State::Timeout);
        return;
    }
    trajectory_has_radio_ = rc_seen_;

    // 始终相对首次提交计时，跨 tick 回绕有效，切段不阻塞 2 ms 控制任务。
    const uint32_t elapsed = now - debug.received_ms;
    const bool equalSpeed = mode == kProbeEqualWheelSpeed;
    const uint32_t duration = equalSpeed ? kEqualWheelDurationMs : kDurationMs;
    if (elapsed >= duration) {
        stop(State::Stop);
        trajectory_.elapsed_ms = duration;
        return;
    }
    trajectory_.elapsed_ms = elapsed;
    if (equalSpeed) {
        trajectory_.cycle = trajectory_.phase = 1;
        Request next{};
        next.action = State::Running;
        next.active = kAllWheels;
        next.received_ms = now;
        for (uint8_t i = 0; i < kWheelCount; ++i) {
            next.rpm[i] = i < 4 ? kEqualMecanumRotorRpm : kEqualOmniRotorRpm;
        }
        publish(next);
        return;
    }
    const uint32_t step = elapsed / kPhaseMs;
    const uint32_t phase = step % kPhases;
    trajectory_.cycle = static_cast<uint8_t>(step / kPhases + 1);
    trajectory_.phase = static_cast<uint8_t>(phase + 1);
    publishVelocity(kTestPath[phase], now, kMaxDebugRpm);
}
#endif // CHASSIS_ENABLE_TIMED_WHEEL_TESTS

void Chassis_Init(void)
{
    switch (kWheelCan) {
    case 1: MX_FDCAN1_Init(); break;
    case 2: MX_FDCAN2_Init(); break;
    case 3: MX_FDCAN3_Init(); break;
    }
    bus = bspFdcanGetHandle(kWheelCan);
    if (!bus || !wheels.init(bus) || !initChassisIo() || !mechanisms.init()) {
        Error_Handler();
        return;
    }
    bspFdcanInitBus(bus);
}

void WheelDebug_Receive(const uint8_t* data, uint32_t length)
{
    input.receive(data, length, HAL_GetTick());
}

void WheelDebug_Disconnect(void)
{
    input.disconnect(HAL_GetTick());
}

void Chassis_Control(void)
{
    const bool linkHealthy = pollChassisIo(drive);
    const Feedback fb = wheels.feedback();
    Request debug;
    uint32_t mode;
    {
        MotorCriticalSection lock;
        debug = input.latest(HAL_GetTick());
        mode = input.mode();
    }
    const Request& request = drive.select(mode, debug, fb);
    const uint32_t now = HAL_GetTick();
    controller.update(request, fb, now);
    BspFdcanStats stats{};
    if (!bspFdcanGetStats(bus, &stats) || stats.bus_off || stats.recovering) {
        controller.stop(State::CanFault);
    } else if (stats.rx_frames != 0U && !wheels.transmit(controller.output())) {
        controller.stop(State::CanFault);
    }
    const uint32_t sequence = request.sequence;
    drive.onOutput(controller.output().state);
    mechanisms.update(drive.status(), linkHealthy, mode == kRadioFollow, debug.sequence);
    const auto& radio = drive.status();
    serviceGimbalLink(linkHealthy, mode == kRadioFollow && radio.armed &&
                      radio.rc_enabled && !radio.rc_stop && controller.output().state != State::CanFault);
    // USB 任务优先级较低，读状态时进入临界区，SWD 可直接观察同名变量。
    g_wheel_status = {now, sequence, kWheelCan, fb, controller.output(),
                      stats.rx_lost, stats.tx_failed, stats.bus_off, drive.status(), drive.trajectory()};
}

void Control_Task(void const* argument)
{
    (void)argument;
    static_assert(configTICK_RATE_HZ == 1000U, "Chassis timing assumes a 1 ms tick");
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        Chassis_Control();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPeriodMs));
    }
}
