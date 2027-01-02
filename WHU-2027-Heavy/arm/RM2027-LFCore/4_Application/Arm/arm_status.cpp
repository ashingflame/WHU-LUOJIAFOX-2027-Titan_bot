#include "arm_status.hpp"
#include "dvc_ws2812.h"
#include "dvc_buzzer.hpp"
#include "tim.h"

namespace arm_status {
volatile Diagnostics diagnostics{};
namespace {
struct Note {
    uint16_t hz;
    uint16_t ms;
};

// A short monophonic buzzer reduction of "只因你太美":
// the "只因你太美 baby" hook repeated. The buzzer only has one square-wave
// channel, so this is intentionally a melody, not an arrangement.
static const Note kBootMelody[] = {
    // 只因你太美
    {262, 150}, {262, 150}, {294, 150}, {330, 150}, {392, 300},
    // baby
    {392, 150}, {330, 150}, {294, 300},
    {0, 120},
    // 只因你太美
    {262, 150}, {262, 150}, {294, 150}, {330, 150}, {392, 300},
    // baby
    {392, 150}, {330, 150}, {294, 300},
    {0, 120},
    // 只因你太美
    {262, 150}, {262, 150}, {294, 150}, {330, 150}, {392, 300},
    // baby
    {392, 150}, {330, 150}, {294, 300},
    {0, 120},
    // 只因你太美
    {262, 150}, {262, 150}, {294, 150}, {330, 150}, {392, 300},
    // baby
    {392, 150}, {330, 150}, {294, 300},
};
static constexpr float kMelodyVolume = 0.80f;
static constexpr uint32_t kMelodyGapMs = 30;

class BootMelody {
public:
    void start(uint32_t now) {
        active_ = true;
        on_ = false;
        index_ = 0;
        next_ms_ = now;
    }
    bool active() const { return active_; }
    void update(uint32_t now) {
        if (!active_) return;
        if (static_cast<int32_t>(now - next_ms_) < 0) return;
        if (on_) {
            buzzer.off();
            on_ = false;
            if (index_ >= count_) {
                active_ = false;
                return;
            }
            next_ms_ = now + kMelodyGapMs;
            return;
        }
        if (index_ >= count_) {
            active_ = false;
            return;
        }
        const Note& n = kBootMelody[index_++];
        if (n.hz == 0U) buzzer.off();
        else buzzer.setTone(static_cast<float>(n.hz), kMelodyVolume);
        on_ = true;
        next_ms_ = now + n.ms;
    }

private:
    static constexpr unsigned count_ = sizeof(kBootMelody) / sizeof(kBootMelody[0]);
    unsigned index_ = 0;
    uint32_t next_ms_ = 0;
    bool active_ = false;
    bool on_ = false;
};

Status status;
BootMelody boot_melody;
uint32_t last_led = 0;
uint8_t pending_beeps = 0;

void signal(uint8_t count) {
    if (!diagnostics.buzzer_ok || !count) return;
    if (boot_melody.active()) {
        pending_beeps = count;
        return;
    }
    buzzer.playBeeps(count);
}
}

void music_init(uint32_t now) {
    MX_TIM12_Init(); // Only PB15, TIM12_CH2. Never start a servo or power output.
    diagnostics.buzzer_ok = buzzer.init();
    if (diagnostics.buzzer_ok) {
        buzzer.setVolume(kMelodyVolume);
        buzzer.off();
        boot_melody.start(now);
    }
}

void music_update(uint32_t now) {
    boot_melody.update(now);
    if (!boot_melody.active() && pending_beeps) {
        buzzer.playBeeps(pending_beeps);
        pending_beeps = 0;
    }
    buzzer.update(now);
    if (buzzer.isPlaying() && !diagnostics.playing) ++diagnostics.beeps_started;
    diagnostics.playing = buzzer.isPlaying();
}

void init() {
    ws2812_init();
    music_init(HAL_GetTick());
    last_led = HAL_GetTick() - 40U;
}

void update(uint32_t now, bool transport, uint32_t mask, uint32_t flags) {
    const uint8_t beep = status.step(now, transport, mask, flags);
    if (beep) signal(beep);
    music_update(now);
    diagnostics.mode = static_cast<uint32_t>(status.state);
    if (now - last_led < 40U) return;
    last_led = now;
    const Rgb c = color(status.state, now);
    if (ws2812_write_rgb(c.r, c.g, c.b)) {
        ++diagnostics.frames;
        diagnostics.rgb = (uint32_t(c.r) << 16) | (uint32_t(c.g) << 8) | c.b;
    }
}
} // namespace arm_status
