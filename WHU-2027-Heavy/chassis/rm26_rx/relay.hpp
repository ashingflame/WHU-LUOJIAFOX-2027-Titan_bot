#pragma once
#include <cstdint>
#include <cstring>

namespace rm26 {
// Single producer/consumer in the UART7 polling loop. Never wait for TXE.
struct TxStats { uint32_t offered, submitted, replaced, expired; };
class Relay {
    uint8_t current[39]{}, pending[39]{};
    unsigned index = sizeof(current);
    bool waiting = false;
    uint32_t queued_ms = 0;
public:
    void offer(volatile TxStats& stats, const uint8_t* frame, uint32_t now) {
        ++stats.offered;
        if (waiting) ++stats.replaced;
        std::memcpy(pending, frame, sizeof(pending));
        queued_ms = now;
        waiting = true;
    }
    bool next(volatile TxStats& stats, uint32_t now, uint8_t& byte) {
        if (index == sizeof(current)) {
            if (!waiting) return false;
            waiting = false;
            if (now - queued_ms >= 40) { ++stats.expired; return false; }
            std::memcpy(current, pending, sizeof(current));
            index = 0;
        }
        byte = current[index++];
        if (index == sizeof(current)) ++stats.submitted;
        return true;
    }
};
}
