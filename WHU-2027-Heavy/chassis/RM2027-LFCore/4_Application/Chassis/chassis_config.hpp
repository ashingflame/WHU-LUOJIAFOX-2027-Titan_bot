#pragma once
#include "dvc_dji_motor.hpp"
#include <stdint.h>

namespace chassis_app {

// 实车六台 C620 共用 MC02 CAN1（hfdcan1），端口由 Makefile 的 WHEEL_CAN 统一指定。
static_assert(WHEEL_CAN >= 1 && WHEEL_CAN <= 3, "WHEEL_CAN must be 1, 2 or 3");
constexpr uint8_t kWheelCan = WHEEL_CAN;
constexpr uint8_t kWheelCount = 6;
constexpr uint8_t kAllWheels = (1U << kWheelCount) - 1U;
// 下标 = 电调 ID - 1。以驱动车身前进为正，1~4 沿用英雄。按架空前进观察修正右全向轮 ID 5、左全向轮 ID 6。
// DjiMotor::sendGroup 会在发送时乘安装方向，反馈原始 RPM 在读取时乘一次。
constexpr int8_t kForwardSign[kWheelCount] = {-1, +1, +1, -1, +1, -1};

// 机械模型尺寸 (mm)。四角麦轮轴心矩形中心为原点，前为 +x，左为 +y。
constexpr float kMecanumWheelbaseMm = 407.0f;
constexpr float kMecanumTrackMm = 383.0f;
constexpr float kOmniTrackMm = 383.0f;
constexpr float kMecanumDiameterMm = 157.76f;
constexpr float kOmniDiameterMm = 152.4f;
constexpr float kOmniOffsetXMm = -6.8f;  // 轴线在中心后方，仅影响滚子自由方向
static_assert(kMecanumWheelbaseMm > 0 && kMecanumTrackMm > 0 && kOmniTrackMm > 0
              && kMecanumDiameterMm > 0 && kOmniDiameterMm > 0, "Invalid wheel geometry");

// LFCore 的减速比定义为转子 RPM / 轮轴 RPM。
// 1~4 原装 M3508。5、6 用 XROLL，轮轴 RPM = 转子 RPM × 17/268。
constexpr float kMecanumReduction = DJI_M3508_DEFAULT_REDUCTION_RATIO;
constexpr float kOmniReduction = 268.0f / 17.0f;
static_assert(kMecanumReduction > 0 && kOmniReduction > 0, "Invalid reduction ratio");

// V 指令按轮缘线速度匹配。W / ALL 直接使用各自的转子 RPM。
constexpr float kOmniForwardRatio = (kMecanumDiameterMm / kOmniDiameterMm)
                                  * (kOmniReduction / kMecanumReduction);
// 45° 麦轮旋转等效力臂 (L+W)/2，全向轮纵向驱动的力臂 B/2。
constexpr float kOmniYawGeometry = kOmniTrackMm / (kMecanumWheelbaseMm + kMecanumTrackMm);
constexpr float kOmniYawRatio = kOmniYawGeometry * kOmniForwardRatio;

constexpr uint32_t kPeriodMs = 2;
constexpr float kDt = kPeriodMs * 0.001f;
constexpr uint32_t kFeedbackTimeoutMs = 10;
constexpr uint32_t kPulseMs = 1000;
// 转子 RPM。调试与 VT13 分开限速，遥控的平移量程和混控后的轮速都受 kMaxRcRpm 限制。
constexpr int kMaxDebugRpm = 2000;        // USB、DAP 单轮、混控及探针跟随
constexpr int kMaxRcRpm = 3000;           // VT13 云台跟随
constexpr int kMaxStepRpm = 10;           // 每次 2 ms，停机时直接归零
constexpr float kMaxCurrentRaw = 3000.0f; // C620 指令单位，调试限幅
constexpr uint8_t kStopTemperatureC = 70;

// 英雄 RMUC 的 PID 输入是 m/s，积分按拍累加。换成转子 RPM 后，
// 换算系数只用于迁移增益，不用它推测新轮径。中轮暂用相同的电机初值。
constexpr float kHeroMpsPerRpm = 0.000415809748903494517209f;
struct SpeedGains {
    float kp, ki, kd, kf, i_max;
};
constexpr SpeedGains kMecanumGains = {
    15000.0f * kHeroMpsPerRpm,
    10.0f * kHeroMpsPerRpm / kDt,
    0.0f,
    1500.0f * kHeroMpsPerRpm,
    2000.0f
};
constexpr SpeedGains kOmniGains = kMecanumGains;

// 英雄 RMUC 跟随模式。角度用度，角速度用 rad/s，增益按 2 ms 逐拍计算。
static_assert(kPeriodMs == 2, "Retune the discrete yaw loop when changing the period");
constexpr float kFollowDeadbandDeg = 3.0f;
constexpr float kFollowKp = 0.2f;
constexpr float kFollowKi = 0.001f;
constexpr float kFollowKd = 0.1f;
constexpr float kFollowMaxIntegral = 0.05f;
constexpr float kFollowMaxYawRate = 5.0f;
constexpr float kFollowMaxAxisMps = 3.0f;

// 物理量转换使用重装的实际轮径和轮距。架空调试仍保留现有六轮限幅。
constexpr float kMecanumMpsPerRpm = 3.141592654f * kMecanumDiameterMm / (60000.0f * kMecanumReduction);
constexpr float kMecanumYawArmM = (kMecanumWheelbaseMm + kMecanumTrackMm) / 2000.0f;

// 遥控器直连底盘，云台板提供相对角。零位和方向由云台板标定。
constexpr uint8_t kYawCan = YAW_CAN;
static_assert((YAW_CAN == 2 || YAW_CAN == 3) && YAW_CAN != WHEEL_CAN, "Invalid yaw bus");
constexpr uint32_t kYawTimeoutMs = 50;
constexpr uint32_t kRcTimeoutMs = 100;
constexpr int kVt13Deadband = 300;     // 英雄 N 档 ch_2、ch_3
constexpr float kVt13Range = 660.0f;
constexpr float kKeyboardNormal = 1.5f / 2.5f; // S 档，Shift 为满幅
constexpr float kRcFilterX = 0.1666666667f;
constexpr float kRcFilterY = 0.3333333333f;
constexpr float kRcMaxMps = kMaxRcRpm * kMecanumMpsPerRpm;

} // namespace chassis_app

// 仅架空测试时取消下一行注释。默认不编译模式 5（90 秒轨迹）和模式 6（10 秒轮轴同速）。
// #define CHASSIS_ENABLE_TIMED_WHEEL_TESTS 1
#ifndef CHASSIS_ENABLE_TIMED_WHEEL_TESTS
#define CHASSIS_ENABLE_TIMED_WHEEL_TESTS 0
#endif
