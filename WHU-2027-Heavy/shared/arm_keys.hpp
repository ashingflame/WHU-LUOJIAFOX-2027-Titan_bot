#pragma once
#include <cstdint>

// The custom six-axis controller owns source key bits 0..2 and bit 7 is the
// legacy arm reset gesture. VT13 F/G/Z travel independently of the six-axis
// source in their own small A5 key frame, so they remain usable when the
// custom controller is offline.
namespace arm_keys {
// Payload bits 3..5 correspond to VT13 keyboard bits 9..11 (F, G, Z).
constexpr uint8_t kVT13F = 0x08u; // VT13 keyboard F, bit 9 in the VT13 keyboard field
constexpr uint8_t kVT13G = 0x10u; // VT13 keyboard G, bit 10 in the VT13 keyboard field
constexpr uint8_t kVT13Z = 0x20u; // VT13 keyboard Z, bit 11 in the VT13 keyboard field
constexpr uint8_t kVT13Mask = kVT13F | kVT13G | kVT13Z;

// Key frame: A5, payload=3, 0, seq, CRC8, 0x12, 0x03, keys, seq_lo, seq_hi,
// CRC16(2). It is independent of the RM26/M27 six-axis source frames.
constexpr uint8_t kFramePayloadLength = 3u;
constexpr uint8_t kFrameCommandLow = 0x12u;
constexpr uint8_t kFrameCommandHigh = 0x03u;
constexpr uint8_t kFrameSize = static_cast<uint8_t>(7u + kFramePayloadLength + 2u);
} // namespace arm_keys
