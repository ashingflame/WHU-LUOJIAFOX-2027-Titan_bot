#include "bridge.hpp"
#include <cstring>

namespace gimbal {
using namespace heavy_link;

void UsbStream::disconnect()
{
    used_ = 0;
    packet.valid = false;
}

void UsbStream::receive(const uint8_t* data, uint32_t size, uint32_t now)
{
    if (!data || !size) { return; }
    if (now - last_ >= kPcExpiry) { disconnect(); }
    last_ = now;
    for (uint32_t i = 0; i < size; ++i) {
        const uint8_t byte = data[i];
        if (!used_ && byte != 'S') { continue; }
        if (used_ == 1 && byte != 'P') { used_ = byte == 'S' ? 1 : 0; continue; }
        buffer_[used_++] = byte;
        if (used_ != kUsbRx) { continue; }
        PcData sample{};
        if (verify_CRC16_check_sum(buffer_, kUsbRx) && decode(sample, buffer_[2], buffer_+3)) {
            memcpy(packet.payload, buffer_+3, 24);
            packet.mode = sample.mode;
            ++packet.frames;
            packet.tick = now;
            packet.valid = true;
            used_ = 0;
        } else {
            ++packet.errors;
            // A truncated report may contain the beginning of the next good one.
            unsigned skip = 1;
            while (skip < used_ && (buffer_[skip] != 'S' ||
                   (skip+1 < used_ && buffer_[skip+1] != 'P'))) { ++skip; }
            used_ -= skip;
            memmove(buffer_, buffer_+skip, used_);
        }
    }
}

Batch imuBatch(const Attitude& sample)
{
    Batch batch{};
    if (!sample.valid) { return batch; }
    batch.size = 3;
    batch.frames[0].id = HEAVY_YAW_ANGLE_ID;
    batch.frames[1].id = HEAVY_YAW_RATE_ID;
    batch.frames[2].id = HEAVY_PITCH_IMU_ID;
    heavy_imu_pack(batch.frames[0].bytes, batch.frames[1].bytes, batch.frames[2].bytes,
                   sample.yaw_deg, sample.yaw_rate, sample.pitch_deg, sample.pitch_rate);
    return batch;
}

Batch pcBatch(const UsbStream::Packet& packet, uint32_t now)
{
    Batch batch{};
    const uint32_t age = now - packet.tick;
    if (!packet.valid || age >= kPcExpiry) {
        batch.size = 1;
        batch.frames[0].id = kPcEnd;
        batch.frames[0].bytes[0] = kPcOffline;
        return batch;
    }
    batch.size = 4;
    uint8_t payload[24];
    memcpy(payload, packet.payload, 24);
    for (unsigned i = 0; i < 3; ++i) {
        batch.frames[i].id = kPcData + i;
        memcpy(batch.frames[i].bytes, payload + 8*i, 8);
    }
    batch.frames[3].id = kPcEnd;
    auto* end = batch.frames[3].bytes;
    end[0] = kPcOnline;
    end[1] = packet.mode;
    put16(end+2, uint16_t(packet.frames));
    end[4] = uint8_t(age);
    put16(end+6, pcChecksum(payload, end));
    return batch;
}

// Hero RMUC packed 43-byte OutputData. Unavailable competition fields stay zero.
void usbReport(uint8_t* bytes, const Attitude& sample)
{
    memset(bytes, 0, kUsbTx);
    bytes[0] = 'S';
    bytes[1] = 'P';
    for (unsigned i = 0; i < 4; ++i) { heavy_write_f32le(bytes + 3 + 4*i, sample.q[i]); }
    heavy_write_f32le(bytes+19, sample.yaw_rad);
    heavy_write_f32le(bytes+23, sample.yaw_rate);
    heavy_write_f32le(bytes+27, sample.pitch_rad);
    heavy_write_f32le(bytes+31, sample.pitch_rate);
    append_CRC16_check_sum(bytes, kUsbTx);
}
} // namespace gimbal
