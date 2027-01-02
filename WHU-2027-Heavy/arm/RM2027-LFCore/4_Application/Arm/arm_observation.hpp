#pragma once
#include <cstdint>

namespace arm {
// User-confirmed physical order, end effector to vehicle. NOT arbitration IDs.
constexpr uint32_t node_by_channel[6] = {1, 2, 3, 4, 5, 6};
struct CanEntry {
    uint32_t id, extended, dlc, frames, last_ms;
    uint8_t bytes[8];
};
struct Bus {
    uint32_t frames, lost, used, untracked, psr, ecr, cccr;
    CanEntry ids[32];
    void record(uint32_t id, bool extended, uint32_t dlc, const uint8_t* data, uint32_t now) volatile {
        ++frames;
        unsigned n = 0;
        while (n < used && (ids[n].id != id || ids[n].extended != extended)) ++n;
        if (n == 32) { ++untracked; return; }
        auto& slot = ids[n];
        slot.id = id;
        slot.extended = extended;
        slot.dlc = dlc;
        for (unsigned i = 0; i < 8; ++i) slot.bytes[i] = i < dlc ? data[i] : 0;
        slot.last_ms = now;
        ++slot.frames;
        if (n == used) ++used;
    }
};
struct View {
    uint32_t now_ms, polls, uart_bytes, uart_errors, poll_gaps, frames_0302, frames_0311;
    uint32_t rejected, stale, invalid, transport_fresh, source_fresh, source_ms, online, flags;
    float q_by_id[6];
    Bus can;
};
static_assert(sizeof(CanEntry) == 28 && sizeof(View) == (28 + 32*7)*4, "SWD viewer layout");
}
