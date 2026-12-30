#pragma once
#include <stdint.h>

namespace chassis_app {

struct GimbalImu {
    float yaw_deg = 0, yaw_rad_s = 0, pitch_deg = 0, pitch_rad_s = 0;
    uint32_t frames = 0, errors = 0, age_ms = UINT32_MAX;
    bool valid = false;
};

// CAN 接收中断按角度、角速度、Pitch 顺序组包，控制任务每拍取一次。
void receiveImu(uint32_t id, const uint8_t* data, uint8_t length);
// 传入 false 会清空已缓存的姿态和未收齐的分帧，之后必须重新收齐一组。
GimbalImu readImu(bool acceptSamples);

} // namespace chassis_app
