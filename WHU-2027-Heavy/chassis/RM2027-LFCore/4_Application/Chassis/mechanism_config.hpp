#pragma once
#include "chassis_config.hpp"

namespace chassis_app {

// 机构总线固定配置。换线构建占用该接口时不向其他总线转发机构指令。
constexpr uint8_t kMechanismCan = 2;
constexpr bool kMechanismsEnabled = kWheelCan != kMechanismCan && kYawCan != kMechanismCan;
#ifndef CAN2_MONITOR_ONLY
#define CAN2_MONITOR_ONLY 0
#endif
constexpr bool kCan2MonitorOnly = CAN2_MONITOR_ONLY != 0;
constexpr bool kGimbalBootHold = kMechanismsEnabled && !kCan2MonitorOnly;
static_assert(kMechanismCan >= 1 && kMechanismCan <= 3, "Invalid mechanism CAN");

struct AxisConfig {
    uint8_t id;      // 电机 ID，不是 CAN 帧标识符
    int8_t sign;
    float reduction; // 转子转速 / 输出轴转速
};

// CAN2 拨码暂定为 1、2、3。先用 g_mechanism_scan 核对，机械方向和减速比按实车校准。
constexpr AxisConfig kFeeder{1, +1, DJI_M3508_DEFAULT_REDUCTION_RATIO};
constexpr AxisConfig kYawMotor{2, +1, 1.0f};
constexpr AxisConfig kPitchMotor{3, +1, 1.0f};

constexpr bool validAxis(AxisConfig axis, uint8_t maxId)
{
    return axis.id >= 1 && axis.id <= maxId && (axis.sign == 1 || axis.sign == -1)
        && axis.reduction > 0.0f;
}
// 独立的 0x200 电流组和 0x1FF 电压组，各自占用 ID 1~4。
static_assert(validAxis(kFeeder, 4) && validAxis(kYawMotor, 4) && validAxis(kPitchMotor, 4)
              && kYawMotor.id != kPitchMotor.id, "Invalid mechanism motor config or TX slot collision");

// 正常版双轴首次同时在线就锁定当前位置。核对 ID 请用 CAN2_MONITOR_ONLY=1 版。
constexpr uint32_t kImuTimeoutMs = 50;
constexpr uint32_t kImuPairMs = 2; // 云台每 4 ms 一组，组内连续发送
// 小齿轮在 P19 减速箱输出轴上，22 齿驱动拨盘的 88 齿。外啮合使拨盘方向相反。
constexpr int32_t kFeederSlots = 8, kPinionTeeth = 22, kDiscTeeth = 88;
constexpr int32_t kFeederStepCdeg = 36000 * kDiscTeeth / (kFeederSlots * kPinionTeeth);
static_assert(kFeederStepCdeg == 18000, "Recheck the feeder step and travel limits");
constexpr uint32_t kFeederTimeoutMs = 5000;
constexpr uint32_t kFeederSettleMs = 60;
constexpr uint32_t kFeederProgressMs = 400;
constexpr float kFeederToleranceDeg = 0.5f;
constexpr int kFeederStopRpm = 10;
constexpr int32_t kFeederMaxRpm = 200;
// 扳机开关连续送弹的转子转速。方向未知，先取低速；实际正反由 kFeeder.sign 和接线决定。
constexpr int32_t kFeederTriggerRpm = 200;
constexpr int16_t kFeederCurrentLimit = 1000;
static_assert(kFeederTimeoutMs * kFeederMaxRpm * 360.0f / 60000.0f >
              kFeederStepCdeg * 0.01f * kFeeder.reduction, "Feeder timeout too short");

// 探针沿用英雄 RMUC shoot.h 的 1 ms 逐拍系数。装载到 LFCore 时再换算时间单位。
struct FeederGains { float kp, ki, kd; };
struct FeederPid { FeederGains position, speed; };
constexpr FeederPid kHeroFeederPid{{8.0f, 0.0f, 4.0f}, {25.0f, 0.0f, 3.0f}};

constexpr float kGimbalTravelLimitDeg = 5.0f; // 初调时两轴相对使能位置的保护范围
constexpr float kGimbalMaxErrorDeg = 3.0f;
constexpr float kGimbalMaxDps = 20.0f;
constexpr float kGimbalVoltageLimit = 1000.0f; // GM6020 原始电压编码，待实测
constexpr int kRightDeadband = 200;
constexpr float kRadPerDeg = 0.01745329252f;

// 对照英雄 RMUC 跟随模式，外环按度计算，微分反馈和内环使用 rad/s。
struct GimbalGains {
    float angleKp, angleKiPerMs, gyroKd, integralLimit, speedKp;
};
constexpr GimbalGains kYawLoop{1.0f, 0.001f, -5.0f, 0.5f, 5000.0f};
constexpr GimbalGains kPitchLoop{1.1f, 0.0f, -1.0f, 0.05f, 2000.0f};
static_assert(kGimbalVoltageLimit <= DJI_GM6020_MAX_COMMAND &&
              kFeederCurrentLimit <= DJI_M3508_MAX_COMMAND, "Mechanism output outside DJI range");

} // namespace chassis_app
