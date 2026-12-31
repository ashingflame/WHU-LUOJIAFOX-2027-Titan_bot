#include "vt13.hpp"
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

void Vt13Receiver::feed(uint8_t byte, ChassisInput& input, uint32_t now)
{
    // 921600 8N1 的一帧约 0.23 ms。允许跨轮询，禁止断流前的半帧拼成新指令。
    if (used_ && now - last_byte_ms_ >= 5U) { reset(); }
    last_byte_ms_ = now;
    if (used_ == 0 && byte != 0xa9) { return; }
    if (used_ == 1 && byte != 0x53) {
        used_ = byte == 0xa9 ? 1 : 0;
        return;
    }
    bytes_[used_++] = byte;
    if (used_ != sizeof(bytes_)) { return; }
    if (verify_CRC16_check_sum(bytes_, sizeof(bytes_))) {
        RadioCommand rc{};
        if (decode(rc)) { input.receiveRadio(rc, now); }
        else { input.invalidateRadio(); }
        used_ = 0;
        return;
    }

    input.invalidateRadio();
    // 丢字节时保留可能属于下一帧的同步头，包括尾部孤立的 A9。
    uint8_t start = 1;
    while (start < used_ && (bytes_[start] != 0xa9 ||
           (start + 1 < used_ && bytes_[start + 1] != 0x53))) { ++start; }
    used_ -= start;
    std::memmove(bytes_, bytes_ + start, used_);
}

} // namespace chassis_app
