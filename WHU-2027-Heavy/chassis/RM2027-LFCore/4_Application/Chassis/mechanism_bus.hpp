#pragma once

#include "dvc_dji_motor.hpp"

namespace chassis_app {

// 按 CAN 帧号记录，调试时无需先假定哪一个反馈属于哪台电机。
struct ScanEntry {
    uint32_t frames = 0, last_ms = 0;
    uint16_t encoder = 0;
    int16_t rpm = 0;
};

// 与轮组独立。encoder 和 current_raw 保留电调原值，转速和角度按机构正方向。
struct AxisFeedback {
    uint32_t frames = 0;
    uint32_t age_ms = UINT32_MAX;
    uint16_t encoder = 0;
    int16_t rpm = 0;
    int16_t current_raw = 0;
    uint8_t temperature = 0;
    uint8_t error = 0;
    bool online = false;
    float travel_deg = 0; // 减速后，相对首帧累计角度，不是机械零位
    float speed_dps = 0;
};

struct MechanismFeedback {
    AxisFeedback feeder, yaw, pitch;
};

class MechanismBus {
public:
    bool init(FDCAN_HandleTypeDef* bus);
    MechanismFeedback feedback() const;
    bool transmit(bool feed, int16_t current, bool stabilize, int16_t yawVoltage, int16_t pitchVoltage);
    bool stopPending() const { return pending_ != 0; }

private:
    DjiMotor feeder_, yaw_, pitch_;
    uint8_t pending_ = 0; // 已有输出，撤销后需补发零帧的组
};

} // namespace chassis_app

extern "C" chassis_app::ScanEntry g_mechanism_scan[11]; // 下标 = 反馈 ID - 0x201
