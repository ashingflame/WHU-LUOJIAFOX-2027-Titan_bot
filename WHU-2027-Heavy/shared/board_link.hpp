#pragma once
#include "imu_link.h"
#include "CRC8_CRC16.h"
#include <cmath>

// 重装自定义扩展。CAN3，标准帧，DLC 8。与英雄保留帧分开。
namespace heavy_link {
constexpr uint32_t kPcData = 0x310, kPcEnd = 0x313, kMotorRequest = 0x320;
constexpr uint32_t kPcExpiry = 100, kRequestExpiry = 50;
constexpr uint8_t kPcOnline = 0xA1, kPcOffline = 0xA0;
constexpr unsigned kUsbRx = 29, kUsbTx = 43;
static_assert(sizeof(float) == 4, "SP uses 32-bit floats");

struct Frame {
    uint32_t id = 0;
    uint8_t bytes[8]{};
};
struct PcData {
    uint8_t mode = 0;
    float yaw = 0, yaw_vel = 0, yaw_acc = 0;
    float pitch = 0, pitch_vel = 0, pitch_acc = 0;
};
struct PcStatus {
    PcData data{};
    uint32_t frames = 0, errors = 0, age_ms = UINT32_MAX;
    uint16_t sequence = 0;
    bool valid = false;
};

inline void put16(uint8_t* dst, uint16_t value)
{
    dst[0] = uint8_t(value);
    dst[1] = uint8_t(value >> 8);
}
inline uint16_t get16(const uint8_t* src)
{
    return uint16_t(src[0] | (uint16_t(src[1]) << 8));
}
inline bool decode(PcData& value, uint8_t mode, const uint8_t* bytes)
{
    const PcData sample{mode, heavy_read_f32le(bytes), heavy_read_f32le(bytes+4),
        heavy_read_f32le(bytes+8), heavy_read_f32le(bytes+12),
        heavy_read_f32le(bytes+16), heavy_read_f32le(bytes+20)};
    if (!(std::fabs(sample.yaw) <= 6.5f && std::fabs(sample.pitch) <= 3.2f &&
          std::isfinite(sample.yaw_vel) && std::isfinite(sample.yaw_acc) &&
          std::isfinite(sample.pitch_vel) && std::isfinite(sample.pitch_acc))) { return false; }
    value = sample;
    return true;
}

inline uint16_t pcChecksum(uint8_t* payload, uint8_t* end)
{
    const uint16_t crc = get_CRC16_check_sum(payload, 24, 0xffff);
    return get_CRC16_check_sum(end, 6, crc);
}

// 三个数据帧后提交，CRC 同时覆盖 24 B 数据、序号、模式和 USB 样本年龄。
class PcReceiver {
public:
    void feed(uint32_t id, const uint8_t* bytes, uint8_t len, uint32_t now)
    {
        if (id < kPcData || id > kPcEnd) { return; }
        if (!bytes || len != 8) { reject(); return; }
        if (id == kPcEnd && bytes[0] == kPcOffline) {
            reset();
            return;
        }
        if (id == kPcData) { index_ = 0; start_ = now; }
        if (id != kPcData + index_ || now - start_ > 4) { reject(); return; }
        if (id != kPcEnd) {
            memcpy(payload_ + 8 * index_++, bytes, 8);
            return;
        }
        index_ = 0;
        uint8_t end[8];
        memcpy(end, bytes, 8);
        const uint16_t seq = get16(end + 2);
        const uint16_t delta = uint16_t(seq - last_.sequence);
        const uint32_t age = uint32_t(end[4]) + (now - start_);
        PcData data;
        if (end[0] != kPcOnline || end[5] != 0 || age >= kPcExpiry ||
            get16(end+6) != pcChecksum(payload_, end) || !decode(data, end[1], payload_)) {
            reject();
            return;
        }
        if (seen_ && (delta == 0 || (delta >= 0x8000 && now - tick_ < kPcExpiry))) {
            ++last_.errors;
            return;
        }
        last_.data = data;
        last_.sequence = seq;
        ++last_.frames;
        last_.valid = seen_ = true;
        tick_ = now - age;
    }

    PcStatus read(uint32_t now, bool healthy)
    {
        if (!healthy) { reset(); }
        last_.age_ms = seen_ ? now - tick_ : UINT32_MAX;
        if (last_.age_ms >= kPcExpiry) { last_.valid = false; last_.data = {}; }
        return last_;
    }
private:
    void reset() { index_ = 0; last_.valid = false; last_.data = {}; }
    void reject() { ++last_.errors; reset(); }
    uint8_t payload_[24]{}, index_ = 0;
    uint32_t tick_ = 0, start_ = 0;
    bool seen_ = false;
    PcStatus last_{};
};

struct MotorRequest {
    uint16_t rpm[3]{};
    bool enable = false;
};
inline Frame requestFrame(const MotorRequest& request, uint8_t sequence)
{
    Frame f{kMotorRequest};
    f.bytes[0] = request.enable ? 0xB1 : 0xB0;
    f.bytes[1] = sequence;
    if (request.enable) {
        for (unsigned i = 0; i < 3; ++i) { put16(f.bytes + 2 + i*2, request.rpm[i]); }
    }
    return f;
}
} // namespace heavy_link
