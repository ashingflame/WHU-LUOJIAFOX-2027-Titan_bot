#include "arm_forward.hpp"
#include "arm_keys.hpp"
#include "mechanism_config.hpp"
#include "usart.h"
#include "CRC8_CRC16.h"
#include "chassis_config.hpp"
#include <cmath>
#include <cstring>

namespace chassis_app {
volatile ArmRelayStatus g_arm_relay{};
volatile ArmRelayTiming g_arm_relay_timing{};
volatile ArmRelayKeys g_arm_relay_keys{};
namespace {
constexpr unsigned kSize = 39;
constexpr unsigned kKeys = 7 + 24;
constexpr uint32_t kArmPeriodMs = 40;
constexpr uint32_t kResyncMs = 4 * kArmPeriodMs;
constexpr uint32_t kFollowTimeoutMs = 100; // Same freshness limit as the arm receiver.
constexpr uint32_t kPairBudgetMs = 2;     // One chassis poll, never a backlog.
alignas(32) uint8_t active[64]; // Own both complete M7 cache lines until UART TC.
uint8_t pending[kSize], earlier[kSize];
bool waiting = false, seen = false, pairReady = false;
volatile bool busy = false;
uint8_t modeKeys = 0; // VT13 F/G/Z levels, sent in the independent key frame
uint32_t modeKeysMs = 0;
uint16_t keySequence = 0;
uint32_t lastKeyTxMs = 0;
alignas(32) uint8_t keyActive[arm_keys::kFrameSize];
bool keyInFlight = false;
constexpr uint32_t kKeyFramePeriodMs = 20;


// A build selects exactly one source for bit 7. Both require a fresh
// neutral VT13 in C mode. C-board firmware already debounces PA0.
enum class KeyPhase { WaitUp, Idle, Down, Release, Pulse };
KeyPhase keyPhase = KeyPhase::WaitUp;
uint32_t lastRadioMs, keySince, pulseAfterFrame;
bool radioEligible = false;
constexpr uint32_t kKeyHoldMs = 1000;
constexpr uint32_t kResetPulseMs = 4 * kArmPeriodMs;

bool allowedFlags(uint8_t flags)
{
    // Relative mapping needs continuous samples, not a mechanical zero.
    // Active drive (bit 1) and fault (bit 2) are never eligible.
    return kCBoardReset ? flags <= 1 : flags == 1;
}

bool readySource(uint32_t now)
{
    return seen && now - g_arm_relay.last_ms < kFollowTimeoutMs &&
           g_arm_relay.online == 0x3f && allowedFlags(g_arm_relay.flags);
}
}

void updateArmModeKeys(bool keyF, bool keyG, bool keyZ, uint32_t now)
{
    modeKeys = static_cast<uint8_t>((keyF ? arm_keys::kVT13F : 0u)
                                  | (keyG ? arm_keys::kVT13G : 0u)
                                  | (keyZ ? arm_keys::kVT13Z : 0u));
    modeKeysMs = now;
}

void cancelArmResetKey()
{
    radioEligible = false;
    keyPhase = KeyPhase::WaitUp;
    g_arm_relay_keys.vt13_left = 0;
}

void updateArmResetKey(bool left, bool eligible, uint32_t now)
{
    if (kCan2MonitorOnly) return;
    if (now - lastRadioMs >= kRcTimeoutMs) cancelArmResetKey();
    lastRadioMs = now;
    g_arm_relay_keys.vt13_left = left;
    if (kCBoardReset) {
        radioEligible = eligible;
        if (!eligible) keyPhase = KeyPhase::WaitUp;
        return;
    }
    if (!eligible || !readySource(now)) {
        keyPhase = KeyPhase::WaitUp;
        return;
    }
    switch (keyPhase) {
    case KeyPhase::WaitUp:
        if (!left) { keyPhase = KeyPhase::Idle; keySince = now; }
        break;
    case KeyPhase::Idle:
        if (left) {
            keyPhase = now - keySince >= 100 ? KeyPhase::Down : KeyPhase::WaitUp;
            keySince = now;
        }
        break;
    case KeyPhase::Down:
        if (!left) {
            keyPhase = now - keySince >= kKeyHoldMs ? KeyPhase::Release : KeyPhase::WaitUp;
            keySince = now;
        }
        break;
    case KeyPhase::Release:
        if (left) keyPhase = KeyPhase::WaitUp;
        else if (now - keySince >= 20) {
            keyPhase = KeyPhase::Pulse;
            keySince = now;
            pulseAfterFrame = g_arm_relay.accepted;
            ++g_arm_relay_keys.vt13_requests;
        }
        break;
    case KeyPhase::Pulse:
        break;
    }
}

void discardArmPending()
{
    waiting = pairReady = false;
    cancelArmResetKey();
}

void offerArmFrame(const uint8_t* frame, uint32_t now)
{
    auto& s = g_arm_relay;
    auto& timing = g_arm_relay_timing;
    ++s.rm26_frames;
    const uint8_t* p = frame + 7;
    float q[6];
    static_assert(sizeof(q) == 24, "RM26 float32 layout");
    // key frames are separate; the source frame keeps only C-board key bits.
    std::memcpy(q, p, sizeof(q));
    bool valid = p[27] == 0x26 && p[25] <= 0x3f && p[26] <= 7;
    for (float x : q) valid = valid && std::isfinite(x);
    if (!valid) { ++s.invalid; discardArmPending(); return; }
    const uint16_t stamp = uint16_t(p[28]) | (uint16_t(p[29]) << 8);
    const uint16_t delta = uint16_t(stamp - s.source_ms);
    const uint32_t gap = now - s.last_ms;
    if (seen && (!delta || (delta >= 0x8000 && gap < kResyncMs))) {
        ++s.stale;
        return;
    }
    if (gap >= kFollowTimeoutMs || delta >= 0x8000 || p[25] != 0x3f || !allowedFlags(p[26]) ||
        (kCBoardReset && seen && p[26] != s.flags))
        cancelArmResetKey();
    if (seen) {
        timing.rx_gap_ms = gap;
        if (gap > timing.rx_max_ms) timing.rx_max_ms = gap;
        if (gap > kFollowTimeoutMs) ++timing.rx_late;
    }
    // Only split two consecutive samples from the SAME UART7 poll. Never
    // queue an old pose across polls, fault/online changes or a link timeout.
    if (!kCan2MonitorOnly && waiting) {
        const bool pair = !busy && !pairReady && gap == 0 && delta == kArmPeriodMs &&
                          // A newer key transition supersedes an older pending level.
                          ((pending[kKeys] ^ frame[kKeys]) & kArmResetMask) == 0 &&
                          p[25] == 0x3f && s.online == p[25] &&
                          p[26] < 4 && s.flags == p[26] && s.completed &&
                          now - s.last_tx_ms < kFollowTimeoutMs;
        if (pair) {
            std::memcpy(earlier, pending, kSize);
        } else {
            s.replaced += pairReady ? 2u : 1u;
        }
        pairReady = pair;
    }
    seen = true;
    s.source_ms = stamp;
    s.last_ms = now;
    s.seq = frame[3];
    s.online = p[25];
    s.flags = p[26];
    for (unsigned i = 0; i < 6; ++i) s.q[i] = q[i];
    ++s.accepted;
    g_arm_relay_keys.rx_keys = frame[kKeys];
    if (frame[kKeys] & kArmResetMask) ++g_arm_relay_keys.rx_reset_frames;
    if (kCan2MonitorOnly) return;
    if (kCBoardReset) {
        // Require low samples before a new rising edge. A high that was
        // already present at startup/reconnection must not trigger later.
        if (!radioEligible || now - lastRadioMs >= kRcTimeoutMs || !readySource(now)) {
            keyPhase = KeyPhase::WaitUp;
        } else if (!(frame[kKeys] & kArmResetMask)) {
            if (keyPhase != KeyPhase::Idle) keySince = now;
            keyPhase = KeyPhase::Idle;
        } else if (keyPhase == KeyPhase::Idle) {
            keyPhase = now - keySince >= 100 ? KeyPhase::Pulse : KeyPhase::WaitUp;
            keySince = now;
        }
    }
    std::memcpy(pending, frame, kSize);
    waiting = true;
}

// Independent VT13 F/G key frame. It uses a separate A5 command and does not
// depend on the six-axis source being present. The arm edge-detects the state;
// sending periodically while VT13 is alive establishes a low baseline and
// makes a held key loss safe.
void serviceKeyTx(uint32_t now)
{
    if (kCan2MonitorOnly) return;
    if (!modeKeysMs || now - modeKeysMs >= kRcTimeoutMs) return;
    if (busy) return;
    if (lastKeyTxMs && now - lastKeyTxMs < kKeyFramePeriodMs) return;

    std::memset(keyActive, 0, sizeof(keyActive));
    keyActive[0] = 0xa5;
    keyActive[1] = arm_keys::kFramePayloadLength;
    keyActive[2] = 0;
    keyActive[3] = static_cast<uint8_t>(keySequence);
    append_CRC8_check_sum(keyActive, 5);
    keyActive[5] = arm_keys::kFrameCommandLow;
    keyActive[6] = arm_keys::kFrameCommandHigh;
    keyActive[7] = modeKeys;
    keyActive[8] = static_cast<uint8_t>(keySequence);
    keyActive[9] = static_cast<uint8_t>(keySequence >> 8);
    append_CRC16_check_sum(keyActive, sizeof(keyActive));
    ++keySequence;

    SCB_CleanDCache_by_Addr(reinterpret_cast<uint32_t*>(keyActive), sizeof(keyActive));
    keyInFlight = true;
    busy = true;
    if (HAL_UART_Transmit_DMA(&huart10, keyActive, sizeof(keyActive)) == HAL_OK) {
        lastKeyTxMs = now;
    } else {
        keyInFlight = false;
        busy = false;
    }
}

void serviceArmTx(uint32_t now)
{
    auto& s = g_arm_relay;
    s.now_ms = now;
    serviceKeyTx(now);
    if (keyPhase != KeyPhase::WaitUp && (!readySource(now) || now - lastRadioMs >= kRcTimeoutMs ||
        (keyPhase == KeyPhase::Pulse && now - keySince >= kResetPulseMs))) cancelArmResetKey();
    if (!waiting) return;
    const uint32_t age = now - s.last_ms;
    if (age >= kArmPeriodMs) {
        s.expired += pairReady ? 2u : 1u;
        discardArmPending();
        return;
    }
    if (busy) return;
    if (pairReady && (age >= kPairBudgetMs || now - s.last_tx_ms >= kFollowTimeoutMs)) {
        pairReady = false;
        ++s.replaced;
    }
    std::memcpy(active, pairReady ? earlier : pending, kSize);
    // Never send a reset on a frame already pending when the gesture completed.
    const bool reset = keyPhase == KeyPhase::Pulse &&
        (kCBoardReset ? (active[kKeys] & kArmResetMask) != 0 :
         (s.accepted != pulseAfterFrame && (!pairReady || s.accepted - pulseAfterFrame > 1U)));
    const uint8_t keys = (active[kKeys] & ~kArmResetMask) | (reset ? kArmResetMask : 0U);
    if (keys != active[kKeys]) {
        active[kKeys] = keys;
        append_CRC16_check_sum(active, kSize);
    }
    SCB_CleanDCache_by_Addr(reinterpret_cast<uint32_t*>(active), sizeof(active));
    busy = true;
    const auto result = HAL_UART_Transmit_DMA(&huart10, active, kSize);
    if (result == HAL_OK) {
        ++s.started;
        if (pairReady) ++g_arm_relay_timing.pair_starts;
        waiting = pairReady; // The next normal poll after TC sends the newer sample.
        pairReady = false;
    } else {
        busy = false;
        if (pairReady) { pairReady = false; ++s.replaced; }
        if (result != HAL_BUSY) { ++s.tx_errors; discardArmPending(); }
    }
}

void armTxError()
{
    ++g_arm_relay.tx_errors;
    keyInFlight = false;
    busy = false;
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef* uart)
{
    if (uart != &huart10) return;
    auto& s = g_arm_relay;
    auto& timing = g_arm_relay_timing;
    const uint32_t now = HAL_GetTick();
    if (keyInFlight) {
        keyInFlight = false;
        busy = false;
        return;
    }
    if (s.completed) {
        const uint32_t gap = now - s.last_tx_ms;
        timing.tx_gap_ms = gap;
        if (gap > timing.tx_max_ms) timing.tx_max_ms = gap;
        if (gap > kFollowTimeoutMs) ++timing.tx_late;
    }
    g_arm_relay_keys.tx_keys = active[kKeys];
    if (active[kKeys] & kArmResetMask) ++g_arm_relay_keys.tx_reset_frames;
    s.last_tx_ms = now;
    ++s.completed;
    busy = false;
}
} // namespace chassis_app
