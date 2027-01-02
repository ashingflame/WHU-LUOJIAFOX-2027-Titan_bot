#pragma once
#include "chassis_input.hpp"

namespace chassis_app {

// VT13 遥控和 A5 自定义帧可跨 DMA 回绕、跨控制周期，也可一批到达多帧。
class Vt13Receiver {
public:
    void feed(uint8_t byte, ChassisInput& input, uint32_t now);
    void reset();

private:
    bool decode(RadioCommand& command);
    uint8_t bytes_[128]{};
    unsigned used_ = 0;
    uint32_t last_byte_ms_ = 0;
};

} // namespace chassis_app
