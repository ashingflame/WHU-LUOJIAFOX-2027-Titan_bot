#pragma once
#include "CRC8_CRC16.h"
#include <cmath>
#include <cstdint>
#include <cstring>

namespace rm26 {
struct Status {
    uint32_t rx_bytes, radio_frames, frames_0302, crc8_errors, crc16_errors;
    uint32_t rejected, repeats, advanced, gaps, last_ms, uart_errors, now_ms;
    float q[6];
    uint16_t source_ms;
    uint8_t keys, online, flags, seq, fresh, ready;
};

class Decoder {
    uint8_t buf[39]{};
    unsigned used = 0;
    uint32_t byte_ms = 0;
    bool seen = false;

    void discard(unsigned count) {
        used -= count;
        std::memmove(buf, buf + count, used);
    }

    void sample(volatile Status& s, uint32_t now) {
        ++s.frames_0302;
        const auto* p = buf + 7;
        float q[6];
        static_assert(sizeof(q) == 24, "MC02 format requires 32-bit floats");
        std::memcpy(q, p, sizeof(q));
        bool valid = p[27] == 0x26 && p[25] <= 63 && p[26] <= 7;
        for (float x : q) valid = valid && std::isfinite(x);
        if (!valid) { ++s.rejected; return; }
        const uint16_t stamp = p[28] | (uint16_t(p[29]) << 8);
        if (seen) {
            const uint16_t delta = uint16_t(stamp - s.source_ms);
            if (!delta) { ++s.repeats; return; }
            if (now - s.last_ms >= 160) { ++s.gaps; s.fresh = 0; }
            else if (delta >= 0x8000) { ++s.rejected; return; }
            else { ++s.advanced; s.fresh = 1; }
        }
        seen = true;
        for (unsigned i = 0; i < 6; ++i) s.q[i] = q[i];
        s.keys = p[24];
        s.online = p[25];
        s.flags = p[26];
        s.seq = buf[3];
        s.source_ms = stamp;
        s.last_ms = now;
#ifdef RM26_RELAY
        accepted = true;
#endif
    }
public:
    void reset() { used = 0; }
    void tick(volatile Status& s, uint32_t now) {
        s.now_ms = now;
        if (now - s.last_ms >= 160) s.fresh = 0;
    }
#ifdef RM26_RELAY
    // Borrow the accepted wire buffer only until the next feed().
    const uint8_t* accept(volatile Status& s, uint8_t b, uint32_t now) {
        accepted = false;
        feed(s, b, now);
        return accepted ? buf : nullptr;
    }
private:
    bool accepted = false;
public:
#endif
    void feed(volatile Status& s, uint8_t b, uint32_t now) {
        tick(s, now);
        ++s.rx_bytes;
        if (now - byte_ms >= 5) reset();
        byte_ms = now;
        buf[used++] = b;
        while (used) {
            const bool radio = buf[0] == 0xa9;
            if (!radio && buf[0] != 0xa5) { discard(1); continue; }
            if (used < 2) return;
            if (radio) {
                if (buf[1] != 0x53) { discard(1); continue; }
                if (used < 21) return;
                if (verify_CRC16_check_sum(buf, 21)) {
                    ++s.radio_frames;
                    discard(21);
                } else discard(1);
                continue;
            }
            if (buf[1] != 30 || (used >= 3 && buf[2] != 0)) { discard(1); continue; }
            if (used < 5) return;
            if (!verify_CRC8_check_sum(buf, 5)) { ++s.crc8_errors; discard(1); continue; }
            if (used < 7) return;
            if (buf[5] != 0x02 || buf[6] != 0x03) { discard(1); continue; }
            if (used < sizeof(buf)) return;
            if (!verify_CRC16_check_sum(buf, sizeof(buf))) {
                ++s.crc16_errors;
                discard(1);
                continue;
            }
            sample(s, now);
            reset();
        }
    }
};
}
