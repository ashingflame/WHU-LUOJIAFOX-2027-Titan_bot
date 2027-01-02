#pragma once
#include <cstdint>

namespace arm_status {
enum class Mode : uint32_t { Waiting, Streaming, Zeroed, Fault, Lost };
struct Rgb { uint8_t r, g, b; };

// Lights report the handheld source and the serial link only. No control authority.
inline Rgb color(Mode state, uint32_t ms) {
    const unsigned phase = ms % 2000U;
    const auto pulse = uint8_t(36 + (phase < 1000 ? phase : 2000 - phase) / 5);
    switch (state) {
    case Mode::Waiting: return {0, 0, pulse};
    case Mode::Zeroed: return {0, pulse, 0};
    case Mode::Fault: return {pulse, uint8_t(pulse / 3), 0};
    case Mode::Lost: return {uint8_t(ms % 500 < 250 ? 230 : 0), 0, 0};
    case Mode::Streaming: break;
    }
    // One complete hue cycle in four seconds, matching the chassis.
    const unsigned hue = ms % 4000U * 1536U / 4000U;
    const auto up = uint8_t(hue & 255U), down = uint8_t(255U - up);
    switch (hue >> 8) {
    case 0: return {255, up, 0};
    case 1: return {down, 255, 0};
    case 2: return {0, 255, up};
    case 3: return {0, down, 255};
    case 4: return {up, 0, 255};
    default: return {255, 0, down};
    }
}

struct Status {
    Mode state = Mode::Waiting;
    bool live = false, previous = false;
    uint32_t changed = 0;

    // Return a one-shot beep count. Filter jitter only for indication.
    uint8_t step(uint32_t now, bool transport, uint32_t mask, uint32_t flags) {
        if (transport != previous) {
            previous = transport;
            changed = now;
        }
        if (!transport) {
            if (live && now - changed >= 320U) {
                live = false;
                state = Mode::Lost;
                return 3;
            }
            return 0;
        }
        const bool connecting = !live;
        if (connecting && now - changed < 400U) return 0;
        live = true;
        if (mask != 0x3fU || flags > 3U) state = Mode::Fault;
        else state = (flags & 1U) ? Mode::Zeroed : Mode::Streaming;
        return connecting ? 2 : 0;
    }
};

struct Diagnostics {
    uint32_t mode, frames, rgb, buzzer_ok, beeps_started, playing;
};
extern volatile Diagnostics diagnostics;
// Buzzer-only boot-melody interface. `init`/`update` also run the legacy
// WS2812 status display; the unified monitor owns its own LEDs and only needs
// these two music hooks.
void music_init(uint32_t now);
void music_update(uint32_t now);
void init();
void update(uint32_t now, bool transport, uint32_t mask, uint32_t flags);
} // namespace arm_status
