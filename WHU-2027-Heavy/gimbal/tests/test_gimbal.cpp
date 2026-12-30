// Host-only. Exercise the actual decoder, IMU receiver and DJI driver.
#include "bridge.hpp"
#include "friction.hpp"
#include "imu_receiver.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <limits>

using namespace gimbal;
using namespace heavy_link;

static uint32_t tick;
static FDCAN_HandleTypeDef port{1};
static int16_t sent[4]{};
static unsigned writes;
static bool fail;
uint32_t HAL_GetTick() { return tick; }
bool bspFdcanSend(FDCAN_HandleTypeDef* bus, uint32_t id, const uint8_t* bytes, uint8_t len)
{
    assert(bus == &port && id == 0x200 && len == 8);
    if (fail) { fail = false; return false; }
    ++writes;
    for (unsigned i = 0; i < 4; ++i) { sent[i] = int16_t((bytes[2*i]<<8) | bytes[2*i+1]); }
    assert(!sent[3]);
    return true;
}

static void testUsb()
{
    // Independently computed reflected CRC16 (0x8408, initial 0xffff).
    const uint8_t golden[] = {83,80,3,0,0,0,63,0,0,128,62,0,0,128,191,0,0,0,191,
                              0,0,192,63,0,0,32,192,22,16};
    static_assert(sizeof golden == kUsbRx, "Hero SP size");
    for (unsigned i = 1; i < kUsbRx; ++i) {
        UsbStream parser;
        parser.receive(golden, i, 0);
        assert(!parser.packet.valid);
        parser.receive(golden+i, kUsbRx-i, 1);
        assert(parser.packet.valid && parser.packet.frames == 1);
    }
    UsbStream parser;
    const uint8_t trash[] = {0x99,'S','P',0,0,'S'};
    parser.receive(trash, sizeof trash, 0);
    uint8_t joined[2*kUsbRx];
    memcpy(joined, golden, kUsbRx);
    memcpy(joined+kUsbRx, golden, kUsbRx);
    parser.receive(joined, sizeof joined, 1);
    assert(parser.packet.frames == 2 && parser.packet.errors == 1);
    joined[4] ^= 0x40;
    parser.receive(joined, kUsbRx, 2);
    assert(parser.packet.frames == 2 && parser.packet.tick == 1);
    memcpy(joined, golden, kUsbRx);
    heavy_write_f32le(joined+23, std::numeric_limits<float>::infinity());
    append_CRC16_check_sum(joined, kUsbRx);
    parser.receive(joined, kUsbRx, 3);
    assert(parser.packet.errors == 3 && parser.packet.frames == 2);
    parser.disconnect();
    parser.receive(golden, 10, 10);
    parser.receive(golden+10, kUsbRx-10, 110);
    assert(!parser.packet.valid);
    std::puts("PASS SP wire bytes, 28 splits, coalescing, resync, CRC, infinity, timeout");

    parser.receive(golden, kUsbRx, 111);
    const auto batch = pcBatch(parser.packet, 114);
    assert(batch.size == 4);
    PcReceiver rx;
    auto feed = [&](const Frame& f, uint32_t ms) { rx.feed(f.id, f.bytes, 8, ms); };
    for (const auto& f : batch.frames) { feed(f, 114); }
    auto pc = rx.read(114, true);
    assert(pc.valid && pc.frames == 1 && pc.age_ms == 3 && pc.data.mode == 3);
    assert(pc.data.yaw == .5f && pc.data.yaw_vel == .25f && pc.data.yaw_acc == -1);
    assert(pc.data.pitch == -.5f && pc.data.pitch_vel == 1.5f && pc.data.pitch_acc == -2.5f);
    for (const auto& f : batch.frames) { feed(f, 201); }
    assert(rx.read(210, true).frames == 1 && !rx.read(211, true).valid);
    auto broken = batch;
    broken.frames[1].bytes[5] ^= 1;
    for (const auto& f : broken.frames) { feed(f, 220); }
    assert(!rx.read(220, true).valid);
    feed(batch.frames[0], 230);
    feed(batch.frames[2], 230);
    feed(batch.frames[3], 230);
    assert(!rx.read(230, true).valid);
    for (const auto& f : batch.frames) { feed(f, 240); }
    assert(!rx.read(240, true).valid); // No resurrection after expiry.
    parser.receive(golden, kUsbRx, 240);
    const auto fresh = pcBatch(parser.packet, 240);
    for (const auto& f : fresh.frames) { feed(f, 240); }
    assert(rx.read(240, true).valid);
    parser.disconnect();
    const auto offline = pcBatch(parser.packet, 241);
    assert(offline.size == 1 && offline.frames[0].bytes[0] == kPcOffline);
    feed(offline.frames[0], 241);
    assert(!rx.read(241, true).valid);
    parser.receive(golden, kUsbRx, 255);
    parser.packet.frames = 65535;
    PcReceiver wrap;
    const auto deliver = [&](uint32_t ms) {
        parser.packet.tick = ms;
        const auto b = pcBatch(parser.packet, ms);
        for (const auto& f : b.frames) { wrap.feed(f.id, f.bytes, 8, ms); }
    };
    deliver(UINT32_MAX - 1);
    ++parser.packet.frames;
    deliver(2);
    assert(wrap.read(2, true).frames == 2 && !wrap.read(2, false).valid);
    std::puts("PASS CAN3 MiniPC round-trip, missing frame, checksum, expiry, replay and wrap");
}

static void testImu()
{
    using namespace chassis_app;
    StartupBias bias;
    const float a[] = {0, 0, 9.81f}, stationary[] = {0, .002f, .004f}, spin[] = {0, .002f, 1.004f};
    assert(!bias.update(a, spin) && !bias.count);
    for (tick = 1; tick <= kCalibrationSamples; ++tick) {
        assert(bias.update(a, stationary) == (tick == kCalibrationSamples));
    }
    assert(std::fabs(bias.offset[2] - stationary[2]) < 1e-5f);
    InsInfo info{};
    Mahony_Info_Typedef filter{};
    assert(!fromIns(info, filter, tick).valid);
    Mahony_Init(&filter, a[0], a[1], a[2]);
    assert(fromIns(info, filter, tick).valid);
    info.gyro[2] = spin[2] - bias.offset[2];
    for (unsigned i = 0; i < 4000; ++i) {
        Mahony_Update(&filter, 0, 0, info.gyro[2], a[0], a[1], a[2]);
        ++tick;
    }
    Mahony_ComputeAngles(&filter);
    info.yaw_angle = filter.EulerAngle[0] * 57.2957795f;
    info.yaw_tol_angle = info.yaw_angle + 360;
    info.pitch_gyro = -30;
    auto s = fromIns(info, filter, tick);
    assert(std::fabs(s.pitch_rate + .523598776f) < 1e-5f);
    assert(s.valid && s.yaw_deg > 228 && s.yaw_deg < 230 && s.yaw_rad < 0);
    assert(std::fabs(s.yaw_rate - 1) < 0.0001f);
    uint8_t tx[kUsbTx];
    usbReport(tx, s);
    assert(tx[0] == 'S' && tx[1] == 'P' && verify_CRC16_check_sum(tx, 43));
    assert(heavy_read_f32le(tx+3) == s.q[0] && heavy_read_f32le(tx+19) == s.yaw_rad);
    assert(heavy_read_f32le(tx+23) == s.yaw_rate && heavy_read_f32le(tx+27) == s.pitch_rad);
    assert(heavy_read_f32le(tx+31) == s.pitch_rate && !get16(tx+39));
    filter.q0 = NAN;
    assert(!fromIns(info, filter, tick).valid);
    std::puts("PASS LFTemplate Mahony filter, stationary bias, continuous yaw field, USB return");

    s.pitch_deg = -12.5f;
    s.pitch_rate = -.625f;
    const auto batch = imuBatch(s);
    assert(batch.size == 3 && batch.frames[0].id == 2 && batch.frames[1].id == 4 &&
           batch.frames[2].id == 0x302);
    auto feed = [&](unsigned i) { const auto& f = batch.frames[i]; receiveImu(f.id, f.bytes, 8); };
    feed(0); feed(1); feed(1); feed(2);
    assert(!readImu(true).valid);
    feed(0); feed(1); tick += 4; feed(2);
    assert(!readImu(true).valid);
    feed(0); feed(1); feed(2);
    auto imu = readImu(true);
    assert(imu.valid && imu.yaw_deg == s.yaw_deg && imu.yaw_rad_s == s.yaw_rate &&
           imu.pitch_deg == -12.5f && imu.pitch_rad_s == -.625f);
    tick += 50;
    assert(!readImu(true).valid && !imuBatch({}).size);
    std::puts("PASS gimbal to chassis IMU receiver, order, units and stale samples");
}

static void testWheels(bool defaults)
{
    Friction controller;
    const Wheel example[3] = {{1,1,100},{2,-1,100},{3,1,100}};
    if (defaults) { assert(controller.init(&port)); }
    else { assert(controller.init(&port, example)); }
    Inbox inbox;
    const MotorRequest request{{10,20,0},true};
    auto receive = [&](bool on, uint8_t seq) {
        auto f = requestFrame(on ? request : MotorRequest{}, seq);
        inbox.receive(f.bytes, 8, tick);
    };
    auto step = [&](bool healthy = true, int hot = 0, bool missing = false) {
        for (int i = 1; i <= 3; ++i) {
            if (missing && i == 2) { continue; }
            const uint8_t bytes[8] = {0,1,0,0,0,0,uint8_t(hot == i ? 70 : 28),0};
            bspFdcanRxHandler(&port, 0x200+i, bytes, 8);
        }
        controller.step(inbox.latest, healthy, tick);
        tick += 2;
        return controller.status.state;
    };
    tick = 100;
    receive(true, 253);
    if (defaults) {
        step();
        receive(false, 254); step();
        receive(true, 255);
        assert(step() == State::Unconfigured && controller.status.online == 7 && writes == 0);
        std::puts("PASS default configuration observes CAN1 IDs 1-3 without transmitting current");
        return;
    }
    assert(step() == State::WaitStop);
    receive(false,254); assert(step() == State::Stopped);
    receive(true,255); assert(step() == State::Running);
    assert(sent[0] > 0 && sent[1] < 0 && !sent[2]);
    receive(true,0); step();
    assert(controller.status.reference[1] == 20 && inbox.latest.sequence == 0);
    tick += 41;
    receive(true,0);
    tick += 8;
    assert(step() == State::LinkLost && !sent[0] && !sent[1] && !sent[2]);
    receive(true,1); assert(step() == State::LinkLost);
    assert(step() == State::WaitStop);
    receive(false,2); step(); receive(true,3); step();
    assert(step(true,1) == State::MotorFault && !sent[0]);
    receive(false,4); step(); receive(true,5); step();
    tick += 12;
    assert(step(true,0,true) == State::MotorFault && !sent[1]);
    receive(false,6); step(); receive(true,7); fail = true;
    assert(step() == State::CanFault && !sent[0]);
    receive(false,8); step(); receive(true,9); step();
    assert(step(false) == State::CanFault && !sent[0]);
    receive(false,10); step(); receive(true,11); step();
    inbox.receive(nullptr, 0, tick);
    receive(true,12);
    assert(step() == State::LinkLost && !sent[0]);
    std::puts("PASS three-channel loop, sign, stop handshake, heartbeat, overheat, loss, TX failure");
}

int main(int argc, char**)
{
    if (argc == 1) { testUsb(); testImu(); }
    testWheels(argc == 1);
}
