#pragma once
#include <stdint.h>
#include <string.h>

// 两块 MC02 共用。经典 CAN 标准帧，DLC=8，IEEE754 binary32 小端。
// 沿用英雄 RMUC 跟随模式的 0x02[4:8] 和 0x04[0:4]，新增 0x302。
// 角度为度，角速度为 rad/s。0x301 仍只表示相对车头的角度。
#define HEAVY_YAW_ANGLE_ID 0x02U
#define HEAVY_YAW_RATE_ID  0x04U
#define HEAVY_PITCH_IMU_ID 0x302U

static inline void heavy_write_f32le(uint8_t* dst, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    for (unsigned i = 0; i < 4; ++i) { dst[i] = (uint8_t)(bits >> (8U * i)); }
}

static inline float heavy_read_f32le(const uint8_t* src)
{
    uint32_t bits = 0;
    for (unsigned i = 0; i < 4; ++i) { bits |= (uint32_t)src[i] << (8U * i); }
    float value;
    memcpy(&value, &bits, sizeof(bits));
    return value;
}

// 供重装云台板生成三帧。英雄原帧中的其他业务字段在这里填零，底盘不解析。
static inline void heavy_imu_pack(uint8_t angle[8], uint8_t rate[8], uint8_t pitch[8],
                                  float yaw_deg, float yaw_rad_s, float pitch_deg, float pitch_rad_s)
{
    memset(angle, 0, 4);
    heavy_write_f32le(angle + 4, yaw_deg);
    heavy_write_f32le(rate, yaw_rad_s);
    memset(rate + 4, 0, 4);
    heavy_write_f32le(pitch, pitch_deg);
    heavy_write_f32le(pitch + 4, pitch_rad_s);
}
