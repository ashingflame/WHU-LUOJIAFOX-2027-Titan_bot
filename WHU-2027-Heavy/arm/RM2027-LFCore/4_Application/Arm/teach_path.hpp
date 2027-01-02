#pragma once
#include "arm_follow.hpp"

namespace teach {
using arm_follow::kAxes;
constexpr uint32_t kPeriod = 20, kCapacity = 3001;
// Common time scaling for all axes. Path load reconstructs through append(),
// so existing Flash paths are re-stretched with this current limit too.
constexpr float kRate = 0.5f; // rad/s, common time scaling for all axes

struct Sample {
    uint16_t ms, raw;
    float angle(unsigned axis) const {
        return arm_follow::decodePosition(raw, arm_follow::kProfile[axis]);
    }
};
struct Row { Sample axis[kAxes]; };
static_assert(sizeof(Row) == 24, "trajectory format");

struct Path {
    Row rows[kCapacity];
    uint32_t count, duration;
    float stretch;

    void clear() { count = duration = 0; stretch = 1.0f; }

    // Commit a complete row only. Reject discontinuities (including PMAX wrap)
    // rather than guessing whether they represent one mechanical revolution.
    bool append(const Row& row) {
        if (count >= kCapacity) return false;
        float ratio = stretch;
        uint32_t end = duration;
        for (unsigned i = 0; i < kAxes; ++i) {
            const Sample s = row.axis[i];
            if (s.raw < 256 || s.raw > 65279 || s.ms > 60020) return false;
            if (!count) {
                if (s.ms > 20) return false; // rebased pre-trigger row can include task jitter
            } else {
                const auto prev = rows[count-1].axis[i];
                const int dt = int(s.ms) - prev.ms;
                if (dt < 9 || dt > 32) return false;
                const float rate = std::fabs(s.angle(i) - prev.angle(i)) * 1000.0f / dt;
                if (rate > 4.0f) return false;
                if (rate > ratio * kRate) ratio = rate / kRate;
            }
            if (s.ms > end) end = s.ms;
        }
        rows[count++] = row;
        duration = end;
        stretch = ratio;
        return true;
    }

    // Piecewise linear interpolation in each motor's own reception time.
    // Constant extension before/after the recorded samples.
    float at(unsigned i, float ms) const {
        uint32_t a = 0, b = count - 1;
        if (ms <= rows[a].axis[i].ms) return rows[a].axis[i].angle(i);
        if (ms >= rows[b].axis[i].ms) return rows[b].axis[i].angle(i);
        while (b - a > 1) {
            const uint32_t mid = (a + b) / 2;
            if (rows[mid].axis[i].ms <= ms) a = mid;
            else b = mid;
        }
        const auto x = rows[a].axis[i], y = rows[b].axis[i];
        return x.angle(i) + (y.angle(i) - x.angle(i)) * ((ms - x.ms) / (y.ms - x.ms));
    }

    // A symmetric binomial filter, padded by 20 ms on both ends. Convex
    // combinations preserve the slew bound, including at direction changes.
    float target(unsigned i, float t) const {
        return (at(i,t-20) + 4*at(i,t-10) + 6*at(i,t) + 4*at(i,t+10) + at(i,t+20)) / 16;
    }
};
} // namespace teach
