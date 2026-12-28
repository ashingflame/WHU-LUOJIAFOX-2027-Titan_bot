#include "chassis_follow.hpp"
#include <cmath>

namespace chassis_app {
namespace {
float limit(float value, float bound)
{
    return value > bound ? bound : (value < -bound ? -bound : value);
}
}

float wrapYawDeg(float degrees)
{
    // 与英雄 angle_change 一致，+180° 归到 -180°。
    float angle = std::fmod(degrees, 360.0f);
    if (angle >= 180.0f) { angle -= 360.0f; }
    if (angle < -180.0f) { angle += 360.0f; }
    return angle;
}

void FollowController::reset()
{
    integral_ = previous_deg_ = 0;
}

BodyVelocity FollowController::update(float vx_mps, float vy_mps, float yaw_deg)
{
    // 英雄模式 1 直接采用底盘坐标系平移，不使用小陀螺的坐标旋转。
    BodyVelocity target{limit(vx_mps, kFollowMaxAxisMps), limit(vy_mps, kFollowMaxAxisMps), 0};
    const float angle = wrapYawDeg(yaw_deg);
    if (std::fabs(angle) < kFollowDeadbandDeg) { return target; }

    // 等价于英雄 -PID_calc(pid, relative_angle, 0)。死区内冻结历史，
    // 跨 ±180° 时差分取最短角，避免微分项出现整圈跳变。
    integral_ = limit(integral_ + kFollowKi * angle, kFollowMaxIntegral);
    const float delta = wrapYawDeg(angle - previous_deg_);
    previous_deg_ = angle;
    target.wz_rad_s = limit(kFollowKp * angle + integral_ + kFollowKd * delta, kFollowMaxYawRate);
    return target;
}

void FollowController::wheelTargets(const BodyVelocity& command, int rpmLimit, int16_t (&rpm)[kWheelCount])
{
    // 保持浮点精度到混控的最后一步，六轮统一缩放、取整。
    mixWheelRpm(command.vx_mps / kMecanumMpsPerRpm, command.vy_mps / kMecanumMpsPerRpm,
                command.wz_rad_s * kMecanumYawArmM / kMecanumMpsPerRpm, rpmLimit, rpm);
}

BodyVelocity estimateVelocity(const Feedback& fb)
{
    // 反馈已经修正安装方向。沿用英雄的四角正解，避免把全向轮自由滚动当作横向反馈。
    const auto& r = fb.rpm;
    const float scale = kMecanumMpsPerRpm * 0.25f;
    return {(r[0] + r[1] + r[2] + r[3]) * scale,
            (r[0] - r[1] + r[2] - r[3]) * scale,
            (r[0] - r[1] - r[2] + r[3]) * scale / kMecanumYawArmM};
}

} // namespace chassis_app
