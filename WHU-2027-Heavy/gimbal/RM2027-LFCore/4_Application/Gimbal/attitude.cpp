#include "attitude.hpp"
#include "gimbal_config.hpp"
#include <cmath>

namespace gimbal {
bool StartupBias::update(const float* a, const float* w)
{
    if (count >= kCalibrationSamples) { return true; }
    const float a2 = a[0]*a[0] + a[1]*a[1] + a[2]*a[2];
    const float w2 = w[0]*w[0] + w[1]*w[1] + w[2]*w[2];
    if (!(a2 >= 81 && a2 <= 112 && w2 < .0025f)) { *this = {}; return false; }
    for (unsigned i = 0; i < 3; ++i) { offset[i] += w[i]; }
    if (++count < kCalibrationSamples) { return false; }
    for (auto& value : offset) { value /= float(kCalibrationSamples); }
    return true;
}

Attitude fromIns(const InsInfo& sample, const Mahony_Info_Typedef& filter, uint32_t tick)
{
    constexpr float toRad = 0.017453292519943295f;
    if (!filter.Init) { return {}; }
    Attitude s{};
    s.q[0] = filter.q0;
    s.q[1] = filter.q1;
    s.q[2] = filter.q2;
    s.q[3] = filter.q3;
    float norm = 0;
    for (float v : s.q) { norm += v*v; }
    if (!(norm > .99f && norm < 1.01f)) { return {}; }
    s.yaw_rad = sample.yaw_angle * toRad;
    s.pitch_rad = sample.pitch_angle * toRad;
    s.yaw_deg = sample.yaw_tol_angle;
    s.pitch_deg = sample.pitch_angle;
    // 机体陀螺投影到世界竖轴，Pitch 沿用模板 ins_config.hpp 的轴映射。
    s.yaw_rate = 2*(s.q[1]*s.q[3]-s.q[0]*s.q[2])*sample.gyro[0]
               + 2*(s.q[0]*s.q[1]+s.q[2]*s.q[3])*sample.gyro[1]
               + (1-2*(s.q[1]*s.q[1]+s.q[2]*s.q[2]))*sample.gyro[2];
    s.pitch_rate = sample.pitch_gyro * toRad;
    s.tick = tick;
    s.valid = std::fabs(s.yaw_deg) <= 1e6f && std::isfinite(s.yaw_rad) &&
              std::fabs(s.pitch_deg) <= 90 && std::fabs(s.yaw_rate) <= 40 &&
              std::fabs(s.pitch_rate) <= 40;
    return s;
}
} // namespace gimbal
