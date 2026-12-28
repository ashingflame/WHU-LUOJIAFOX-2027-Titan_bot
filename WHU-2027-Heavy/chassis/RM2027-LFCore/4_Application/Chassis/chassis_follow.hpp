#pragma once
#include "chassis_controller.hpp"

namespace chassis_app {

// 车体系，前、左、逆时针为正。yaw_deg 是云台相对车头的角度。
struct BodyVelocity {
    float vx_mps = 0, vy_mps = 0, wz_rad_s = 0;
};

float wrapYawDeg(float degrees);
BodyVelocity estimateVelocity(const Feedback& fb);

class FollowController {
public:
    void reset();
    BodyVelocity update(float vx_mps, float vy_mps, float yaw_deg);
    static void wheelTargets(const BodyVelocity& command, int rpmLimit, int16_t (&rpm)[kWheelCount]);

private:
    float integral_ = 0;
    float previous_deg_ = 0;
};

} // namespace chassis_app
