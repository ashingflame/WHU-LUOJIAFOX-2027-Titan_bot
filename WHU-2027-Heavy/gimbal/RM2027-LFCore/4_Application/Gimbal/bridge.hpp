#pragma once
#include "board_link.hpp"
#include "attitude.hpp"

namespace gimbal {
class UsbStream {
public:
    // Single producer in CDC receive interrupt. Read under the interrupt lock.
    void receive(const uint8_t* data, uint32_t size, uint32_t now);
    void disconnect();
    struct Packet {
        uint8_t payload[24]{}, mode = 0;
        uint32_t frames = 0, errors = 0, tick = 0;
        bool valid = false;
    };
    Packet packet{};
private:
    uint8_t buffer_[heavy_link::kUsbRx]{};
    unsigned used_ = 0;
    uint32_t last_ = 0;
};

struct Batch {
    heavy_link::Frame frames[4]{};
    unsigned size = 0;
};

Batch imuBatch(const Attitude& sample);
Batch pcBatch(const UsbStream::Packet& packet, uint32_t now);
void usbReport(uint8_t* bytes, const Attitude& sample);
} // namespace gimbal
