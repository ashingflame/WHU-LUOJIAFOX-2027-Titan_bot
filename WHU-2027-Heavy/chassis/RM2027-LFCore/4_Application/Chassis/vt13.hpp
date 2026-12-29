#pragma once
#include "chassis_input.hpp"

namespace chassis_app {

// VT13 的 A9 53 帧可跨 DMA 回绕、跨控制周期，也可一批到达多帧。
class Vt13Receiver {
public:
    void feed(uint8_t byte, ChassisInput& input, uint32_t now);
    void reset() { used_ = 0; }

private:
    bool decode(RadioCommand& command);
    uint8_t bytes_[21]{};
    uint8_t used_ = 0;
    uint32_t last_byte_ms_ = 0;
};

} // namespace chassis_app
