#pragma once
#include "CRC8_CRC16.h"
#include "arm_keys.hpp"
#include <cmath>
#include <cstdint>
#include <cstring>

namespace arm_link {
// Compatibility candidate from controller/applications/arm_packet.c. No enable command.
constexpr unsigned kSize = 69;
constexpr unsigned kShortSize = 39;
constexpr uint32_t kTimeoutMs = 100; // monitor indicator only
struct Sample {
    float q[6]{}, dq[6]{};
    uint32_t source_ms = 0;
    uint8_t keys = 0, online = 0, flags = 0, version = 0;
    bool has_velocity = false;
};
inline uint32_t le32(const uint8_t* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
inline float readFloat(const uint8_t* p) {
    static_assert(sizeof(float) == 4, "float32 required");
    const auto bits = le32(p);
    float x;
    std::memcpy(&x, &bits, sizeof(x));
    return x;
}

class Receiver {
public:
    Sample sample{};
    // VT13 F/G/Z state arrives in its own small key frame and is deliberately
    // independent of the six-axis source sample/freshness.
    uint8_t vt13_keys = 0;
    uint32_t key_frames = 0, key_ms = 0;
    uint16_t key_sequence = 0;
    uint32_t frames = 0, rejected = 0, stale = 0, invalid = 0;
    uint32_t frames_0302 = 0, frames_0311 = 0;
    bool transport_fresh(uint32_t now) const { return advancing_ && now - last_ms_ < 160; }
    bool fresh(uint32_t now) const { return healthy_ && now - last_ms_ < kTimeoutMs; }
    void disconnect() { used_ = 0; healthy_ = advancing_ = false; }
    // Give the caller a complete wire frame only after CRC and command checks.
    // Forward even source faults so the recipient can invalidate old data.
    bool feed(uint8_t byte, uint32_t now) {
        if (used_ && now - byte_ms_ >= 10) { disconnect(); }
        byte_ms_ = now;
        if (used_ == 0 && byte != 0xa5) { return false; }
        buf_[used_++] = byte;
        while (used_ && !prefixOk()) {
            ++rejected;
            healthy_ = advancing_ = false;
            unsigned next = 1;
            while (next < used_ && buf_[next] != 0xa5) { ++next; }
            used_ -= next;
            std::memmove(buf_, buf_ + next, used_);
        }
        if (used_ < 2 || used_ != frameSize()) { return false; }
        used_ = 0;
        if (buf_[1] == arm_keys::kFramePayloadLength) {
            const uint8_t* k = buf_ + 7;
            vt13_keys = k[0];
            key_sequence = uint16_t(k[1]) | (uint16_t(k[2]) << 8);
            ++key_frames;
            key_ms = now;
            return true;
        }
        const bool compact = buf_[1] == 30;
        if (compact) { ++frames_0302; } else { ++frames_0311; }
        ++frames;
        const uint8_t* p = buf_ + 7;
        sample.keys = p[24];
        sample.online = p[25];
        sample.flags = p[26];
        sample.version = p[27];
        sample.has_velocity = !compact;
        sample.source_ms = compact ? uint32_t(p[28]) | (uint32_t(p[29]) << 8) : le32(p + 28);
        const bool known = sample.version == (compact ? 0x26 : 1);
        bool valid = known && sample.online <= 63 && sample.flags <= 7
                     && (compact || le32(p + 56) == 0);
        for (unsigned i = 0; i < 6; ++i) {
            sample.q[i] = readFloat(p + 4*i);
            sample.dq[i] = compact ? 0.0f : readFloat(p + 32 + 4*i);
            valid = valid && std::isfinite(sample.q[i]) && std::isfinite(sample.dq[i]);
        }
        const bool ok = valid && sample.online == 0x3f && (sample.flags == 1 || sample.flags == 3);
        healthy_ = advancing_ = false;
        if (!ok) ++invalid;
        if (!valid) return true;
        auto& clock = compact ? rm26_ : rm27_;
        const uint32_t delta = (sample.source_ms - clock.stamp) & (compact ? 0xffffu : 0xffffffffu);
        const bool gap = clock.seen && now - clock.ms >= 160;
        if (clock.seen && (!delta || (!gap && delta >= (compact ? 0x8000u : 0x80000000u)))) {
            ++stale;
        } else {
            // Following a pause, take a baseline first. A second advancing stamp confirms recovery.
            advancing_ = clock.seen && !gap;
            healthy_ = ok && !gap;
            clock.seen = true;
            clock.stamp = sample.source_ms;
            last_ms_ = clock.ms = now;
        }
        return true;
    }
    const uint8_t* wire() const { return buf_; } // only until next feed()
    unsigned frameSize() const {
        if (buf_[1] == 30) return kShortSize;
        if (buf_[1] == 60) return kSize;
        if (buf_[1] == arm_keys::kFramePayloadLength) return arm_keys::kFrameSize;
        return kSize; // prefixOk rejects unknown lengths
    }
private:
    bool prefixOk() {
        if (used_ >= 2 && !(buf_[1] == 60 || buf_[1] == 30 ||
                            buf_[1] == arm_keys::kFramePayloadLength)) {
            return false;
        }
        if (used_ >= 3 && buf_[2] != 0) return false;
        if (used_ >= 5 && !verify_CRC8_check_sum(buf_, 5)) return false;
        if (used_ >= 6) {
            const bool key = buf_[1] == arm_keys::kFramePayloadLength;
            const uint8_t expected = key ? arm_keys::kFrameCommandLow
                                         : (buf_[1] == 30 ? 0x02u : 0x11u);
            if (buf_[5] != expected) return false;
        }
        if (used_ >= 7 && buf_[6] != 3) return false;
        if (used_ >= frameSize() && !verify_CRC16_check_sum(buf_, frameSize())) return false;
        return true;
    }
    uint8_t buf_[kSize]{};
    unsigned used_ = 0;
    struct SourceClock { bool seen = false; uint32_t stamp = 0, ms = 0; };
    SourceClock rm26_{}, rm27_{};
    bool healthy_ = false, advancing_ = false;
    uint32_t last_ms_ = 0, byte_ms_ = 0;
};
} // namespace arm_link
