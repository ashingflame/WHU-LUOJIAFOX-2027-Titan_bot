#pragma once
#include <cstdint>

namespace chassis_app {
// Read-only debugger snapshot. TX complete confirms the local UART, not the peer.
struct ArmRelayStatus {
    uint32_t now_ms, rx_bytes, radio_ok, radio_bad, uart7_errors, dma_gaps;
    uint32_t crc8_errors, crc16_errors, other_frames, rm26_frames;
    uint32_t invalid, stale, accepted, last_ms, source_ms, seq, online, flags;
    uint32_t started, completed, replaced, expired, tx_errors, last_tx_ms;
    float q[6];
};
extern volatile ArmRelayStatus g_arm_relay;

// Separate SWD counters keep the original watch_arm.py snapshot ABI intact.
struct ArmRelayTiming {
    uint32_t rx_gap_ms, rx_max_ms, rx_late;
    uint32_t tx_gap_ms, tx_max_ms, tx_late;
    uint32_t pair_starts;
};
extern volatile ArmRelayTiming g_arm_relay_timing;

// RM26 payload[24], wire byte 31. Report frames, NOT motor actions or acknowledgements.
#if defined(ARM_RESET_FROM_CBOARD) && ARM_RESET_FROM_CBOARD
constexpr bool kCBoardReset = true;
#else
constexpr bool kCBoardReset = false;
#endif
constexpr uint8_t kArmResetMask = 0x80u;
struct ArmRelayKeys {
    uint32_t rx_keys, tx_keys, rx_reset_frames, tx_reset_frames;
    uint32_t vt13_left, vt13_requests;
};
extern volatile ArmRelayKeys g_arm_relay_keys;

// One producer in the existing control task. No motor or control-state access.
// The VT13 F/G/Z mode keys are forwarded in a separate A5 key frame, not in
// the RM26 source keys. The arm detects the edges. They do not depend on the
// custom six-axis controller or on the reset-key gesture.
void updateArmModeKeys(bool keyF, bool keyG, bool keyZ, uint32_t now);
void updateArmResetKey(bool left, bool eligible, uint32_t now);
void cancelArmResetKey();
void offerArmFrame(const uint8_t* frame, uint32_t now);
void serviceArmTx(uint32_t now);
void discardArmPending();
void armTxError();
} // namespace chassis_app
