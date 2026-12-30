#include "imu_receiver.hpp"
#include "imu_link.h"
#include "mechanism_config.hpp"
#include <cmath>

namespace chassis_app {
namespace {
static_assert(sizeof(float) == 4, "IMU link needs 32-bit float");
GimbalImu latest{}, partial{};
uint32_t first_ms = 0, sample_ms = 0;
uint8_t mask = 0;
bool rejected = false;

void reject()
{
    rejected = true;
    mask = 0;
    ++latest.errors;
}
}

void receiveImu(uint32_t id, const uint8_t* data, uint8_t length)
{
    if (id != HEAVY_YAW_ANGLE_ID && id != HEAVY_YAW_RATE_ID && id != HEAVY_PITCH_IMU_ID) { return; }
    if (length != 8 || !data) { reject(); return; }
    const uint32_t now = HAL_GetTick();
    const uint8_t part = id == HEAVY_YAW_ANGLE_ID ? 1 : id == HEAVY_YAW_RATE_ID ? 2 : 4;
    // FIFO 顺序固定。只接受由 Yaw 角开始，且在下一次采样发送前收齐的三帧。
    if (part == 1) {
        mask = 0;
        first_ms = now;
    } else if (mask != part - 1 || now - first_ms > kImuPairMs) {
        mask = 0;
        ++latest.errors;
        return;
    }
    if (part == 1) {
        partial.yaw_deg = heavy_read_f32le(data + 4);
        // 英雄 INS.YawTotalAngle 可跨多圈。
        if (!std::isfinite(partial.yaw_deg) || std::fabs(partial.yaw_deg) > 1.0e6f) { reject(); return; }
    } else if (part == 2) {
        partial.yaw_rad_s = heavy_read_f32le(data);
        if (!std::isfinite(partial.yaw_rad_s) || std::fabs(partial.yaw_rad_s) > 40) { reject(); return; }
    } else {
        partial.pitch_deg = heavy_read_f32le(data);
        partial.pitch_rad_s = heavy_read_f32le(data + 4);
        if (!std::isfinite(partial.pitch_deg) || std::fabs(partial.pitch_deg) > 90 ||
            !std::isfinite(partial.pitch_rad_s) || std::fabs(partial.pitch_rad_s) > 40) {
            reject();
            return;
        }
    }
    mask |= part;
    if (mask == 7) {
        partial.frames = latest.frames + 1;
        partial.errors = latest.errors;
        partial.valid = true;
        latest = partial;
        sample_ms = first_ms;
        mask = 0;
    }
}

GimbalImu readImu(bool acceptSamples)
{
    MotorCriticalSection lock;
    if (!acceptSamples || rejected) {
        mask = 0;
        rejected = false;
        latest.valid = false;
    }
    latest.age_ms = latest.frames ? HAL_GetTick() - sample_ms : UINT32_MAX;
    if (latest.age_ms >= kImuTimeoutMs) { latest.valid = false; }
    return latest;
}

} // namespace chassis_app
