#pragma once
#include <stdint.h>

namespace gimbal {
// IMU 轴映射沿用 ../INS/ins_config.hpp 。
constexpr uint32_t kCalibrationSamples = 1000;
constexpr uint32_t kSampleTimeoutMs = 5;
constexpr uint8_t kMotorCan = 1, kBoardCan = 3;
constexpr uint32_t kFeedbackTimeoutMs = 10;
constexpr uint8_t kTemperatureLimit = 70;
// 台架软件初值。C620 原始指令单位，尚未实机整定。
constexpr float kKp = 1.0f, kKi = 0.5f, kIntegralLimit = 100, kCurrentLimit = 500;
constexpr int kRampRpm = 10;
struct Wheel {
    uint8_t id;
    int8_t direction;
    uint16_t max_rpm;
};
// 未实测的方向和速度上限均为零。任一路未定，三路保持停机。
constexpr Wheel kWheels[3] = {{1, 0, 0}, {2, 0, 0}, {3, 0, 0}};
} // namespace gimbal
