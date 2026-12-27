#pragma once
#include <stdint.h>

// 重装两板共用。经典 CAN 标准数据帧，8 字节。角度 = 云台相对车头，逆时针为正。
// 从云台板复制本头文件即可打包，不依赖 HAL、浮点格式或 C 结构体布局。
#define HEAVY_YAW_CAN_ID 0x301U
#define HEAVY_YAW_DLC 8U
#define HEAVY_YAW_VERSION 1U

static inline void heavy_yaw_pack(uint8_t data[8], int32_t angle_cdeg, uint16_t sequence, uint8_t valid)
{
    if (angle_cdeg < -18000 || angle_cdeg > 18000) {
        valid = 0;
        angle_cdeg = 0;
    }
    data[0] = 0x59;
    data[1] = HEAVY_YAW_VERSION;
    data[2] = (uint8_t)((uint16_t)angle_cdeg >> 8);
    data[3] = (uint8_t)angle_cdeg;
    data[4] = valid == 1U ? 1U : 0U;
    data[5] = 0;
    data[6] = (uint8_t)(sequence >> 8);
    data[7] = (uint8_t)sequence;
}

static inline int heavy_yaw_unpack(const uint8_t data[8], int32_t* angle_cdeg, uint16_t* sequence)
{
    if (data[0] != 0x59 || data[1] != HEAVY_YAW_VERSION || data[4] != 1U || data[5] != 0) {
        return 0;
    }
    int32_t value = ((int32_t)data[2] << 8) | data[3];
    if (value >= 32768) { value -= 65536; }
    if (value < -18000 || value > 18000) { return 0; }
    *angle_cdeg = value;
    *sequence = (uint16_t)(((uint16_t)data[6] << 8) | data[7]);
    return 1;
}
