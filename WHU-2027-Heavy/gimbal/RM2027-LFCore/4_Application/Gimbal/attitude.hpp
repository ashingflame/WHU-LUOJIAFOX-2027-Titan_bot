#pragma once
#include "app_ins.h"
#include "alg_mahony.h"
#include <stdint.h>

namespace gimbal {
struct Attitude {
    float q[4]{}, yaw_rad = 0, pitch_rad = 0;
    float yaw_deg = 0, pitch_deg = 0, yaw_rate = 0, pitch_rate = 0;
    uint32_t tick = 0;
    bool valid = false;
};
// Adapter for the LFTemplate INS task. Fusion and yaw unwrapping stay in app_ins.cpp.
Attitude fromIns(const InsInfo& sample, const Mahony_Info_Typedef& filter, uint32_t tick);
struct StartupBias {
    uint32_t count = 0;
    float offset[3]{};
    bool update(const float* accel, const float* gyro);
};
void publish(const Attitude& sample, uint32_t calibration, bool failure);
} // namespace gimbal
