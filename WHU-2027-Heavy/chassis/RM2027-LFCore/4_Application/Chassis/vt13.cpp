#include "vt13.hpp"
#include "arm_forward.hpp"
#include "CRC8_CRC16.h"
#include <cstring>

namespace chassis_app {
namespace {
float normalized(int value)
{
    if (value >= -kVt13Deadband && value <= kVt13Deadband) { return 0; }
    if (value >= kVt13Range) { return 1; }
    if (value <= -kVt13Range) { return -1; }
    return value / kVt13Range;
}
}

bool Vt13Receiver::decode(RadioCommand& command)
{
    // 复用英雄 VT13_control.c 的位序，避免依赖 Keil 的有符号位域布局。
    const auto* b = bytes_;
    const int axes[] = {
        ((b[2] | (b[3] << 8)) & 0x7ff) - 1024,
        (((b[3] >> 3) | (b[4] << 5)) & 0x7ff) - 1024,
        (((b[4] >> 6) | (b[5] << 2) | (b[6] << 10)) & 0x7ff) - 1024,
        (((b[6] >> 1) | (b[7] << 7)) & 0x7ff) - 1024
    };
    for (int value : axes) {
        if (value < -700 || value > 700) { return false; }
    }
    command.mode = (b[7] >> 4) & 3;
    command.ch0 = axes[0];
    command.ch1 = axes[1];
    command.ch2 = axes[2];
    command.ch3 = axes[3];
    const uint8_t keys = b[17];
    // 扳机键在帧偏移 76 位（byte9 bit4）；键盘为偏移 136 的 16 位。
    command.trigger = (b[9] & 0x10U) != 0U;
    // 拨轮在帧偏移 65 位（payload bit 49），11 位，中心 1024，可正可负。
    const int dial = int(((b[8] >> 1) | (b[9] << 7)) & 0x7ff) - 1024;
    command.dial = normalized(dial);
    if (command.mode == 3 || (b[7] & 0x40)) { return false; } // 非法档或暂停，必须重新解锁
    command.enabled = command.mode != 0;
    // W+S 或 A+D 运行时抵消，但切档时松开其中一个会突然起步。
    const bool keysReleased = (keys & 0x0fU) == 0;
    if (command.mode == 2) {
        // S 档键盘，W/S、A/D 反向同时按下时相互抵消。滚轮不触发小陀螺。
        const float speed = (keys & 0x10) ? 1.0f : kKeyboardNormal;
        command.forward = (int(bool(keys & 1)) - int(bool(keys & 2))) * speed;
        command.left = (int(bool(keys & 4)) - int(bool(keys & 8))) * speed;
        command.neutral = keysReleased;
    } else {
        // N 档使用英雄左杆映射。停机档也保留杆量，用于检查回中。
        command.forward = normalized(axes[2]);
        command.left = normalized(-axes[3]);
        command.neutral = command.forward == 0 && command.left == 0 && (command.enabled || keysReleased);
    }
    return true;
}

void Vt13Receiver::reset()
{
    used_ = 0;
    cancelArmResetKey();
}

void Vt13Receiver::feed(uint8_t byte, ChassisInput& input, uint32_t now)
{
    auto& stats = g_arm_relay;
    ++stats.rx_bytes;
    if (used_ && now - last_byte_ms_ >= 5U) {
        if (bytes_[0] == 0xa5 && used_ >= 5) input.invalidateRadio();
        reset();
    }
    last_byte_ms_ = now;
    if (!used_ && byte != 0xa9 && byte != 0xa5) return;
    bytes_[used_++] = byte;
    while (used_) {
        unsigned consumed = 1;
        if (bytes_[0] == 0xa9) {
            if (used_ < 2) return;
            if (bytes_[1] == 0x53) {
                if (used_ < 21) return;
                RadioCommand rc{};
                if (verify_CRC16_check_sum(bytes_, 21)) {
                    consumed = 21;
                    if (decode(rc)) {
                        ++stats.radio_ok;
                        // Keyboard bits 8..15 live in byte 18. F is bit 9,
                        // G is bit 10 and Z is bit 11; they are relayed in an
                        // independent key frame.
                        updateArmModeKeys((bytes_[18] & 0x02U) != 0U,
                                          (bytes_[18] & 0x04U) != 0U,
                                          (bytes_[18] & 0x08U) != 0U, now);
                        // VT13 offset 63 is the left custom key. Offset 62 remains STOP.
                        const bool centered = rc.mode == 0 && rc.neutral && !rc.trigger && rc.dial == 0 &&
                            rc.ch0 >= -kVt13Deadband && rc.ch0 <= kVt13Deadband &&
                            rc.ch1 >= -kVt13Deadband && rc.ch1 <= kVt13Deadband;
                        updateArmResetKey((bytes_[7] & 0x80U) != 0, centered, now);
                        input.receiveRadio(rc, now);
                    } else {
                        cancelArmResetKey();
                        ++stats.radio_bad;
                        input.invalidateRadio();
                    }
                } else {
                    cancelArmResetKey();
                    ++stats.radio_bad;
                    input.invalidateRadio();
                }
            }
        } else if (bytes_[0] == 0xa5) {
            if (used_ < 5) return;
            const unsigned size = 9u + bytes_[1] + (unsigned(bytes_[2]) << 8);
            if (!verify_CRC8_check_sum(bytes_, 5)) {
                cancelArmResetKey();
                ++stats.crc8_errors;
            } else if (size > sizeof(bytes_)) {
                ++stats.other_frames;
                input.invalidateRadio();
                reset();
                return;
            } else {
                if (used_ < size) return;
                // Consume the whole envelope: embedded A9 53 never becomes a radio command.
                consumed = size;
                if (!verify_CRC16_check_sum(bytes_, size)) {
                    ++stats.crc16_errors;
                    // A truncated envelope could have swallowed a STOP byte sequence.
                    input.invalidateRadio();
                    discardArmPending();
                } else if (size == 39 && bytes_[5] == 2 && bytes_[6] == 3) {
                    offerArmFrame(bytes_, now);
                } else {
                    ++stats.other_frames;
                }
            }
        }
        used_ -= consumed;
        if (used_) std::memmove(bytes_, bytes_ + consumed, used_);
    }
}
} // namespace chassis_app
