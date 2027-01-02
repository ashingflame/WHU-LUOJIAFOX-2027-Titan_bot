#include "dm_query.hpp"
#include "arm_status.hpp"
#include "arm_link.hpp"
#include "arm_observation.hpp"
#include <array>
#include <cassert>
#include <cstdio>

using Frame = std::array<uint8_t, arm_link::kSize>;
// controller/tests/test_bridge.py, FRAME. Only axis 6 online, fault latched.
const Frame golden{{
    0xa5,0x3c,0x00,0xa5,0x36,0x11,0x03,
    0,0,0x80,0x3f, 0,0,0,0xc0, 0,0,0,0x3f, 0,0,0x40,0x40, 0,0,0x80,0x40, 0,0,0xa0,0x40,
    0x80,0x20,4,1, 0xef,0xcd,0xab,0x12,
    0,0,0x80,0xbf, 0,0,0,0x3f, 0,0,0,0x40, 0,0,0x40,0x40, 0,0,0x80,0xc0, 0,0,0xa0,0xc0,
    0,0,0,0,0x03,0xd0
}};
Frame good(uint32_t stamp) {
    Frame f = golden;
    f[31] = 1;
    f[32] = 0x3f;
    f[33] = 1;
    for (unsigned i = 0; i < 4; ++i) { f[35+i] = stamp >> (8*i); }
    append_CRC16_check_sum(f.data(), f.size());
    return f;
}
template<class T>
unsigned feed(arm_link::Receiver& r, const T& f, uint32_t ms) {
    unsigned n = 0;
    for (auto b : f) { n += r.feed(b, ms); }
    return n;
}
void testStatus() {
    using namespace arm_status;
    Status s;
    assert(s.step(0, false, 0, 0) == 0 && s.state == Mode::Waiting);
    s.step(10, true, 63, 0);
    assert(s.step(409, true, 63, 0) == 0 && s.state == Mode::Waiting);
    assert(s.step(410, true, 63, 0) == 2 && s.state == Mode::Streaming);
    assert(s.step(500, true, 63, 0) == 0);
    assert(color(s.state, 0).r == 255 && color(s.state, 2000).r == 0);
    assert(s.step(600, true, 63, 1) == 0 && s.state == Mode::Zeroed);
    assert(s.step(700, true, 62, 1) == 0 && s.state == Mode::Fault);
    assert(s.step(800, true, 63, 5) == 0 && s.state == Mode::Fault);
    assert(s.step(900, false, 63, 5) == 0);
    assert(s.step(1150, true, 63, 0) == 0 && s.state == Mode::Streaming);
    assert(s.step(1200, false, 63, 0) == 0);
    assert(s.step(1520, false, 63, 0) == 3 && s.state == Mode::Lost);
    assert(s.step(4500, false, 63, 0) == 0);
    assert(s.step(UINT32_MAX-199, true, 63, 0) == 0);
    assert(s.step(200, true, 63, 0) == 2 && s.state == Mode::Streaming);
    assert(s.step(201, true, 63, 0) == 0);
    std::puts("PASS arm LED, one-shot beeps, debounce, dropout and tick rollover");
}

int main() {
    testStatus();
    arm_link::Receiver r;
    assert(feed(r, golden, 0) == 1 && !r.fresh(0) && r.invalid == 1);
    assert(r.sample.q[1] == -2 && r.sample.dq[5] == -5 && r.sample.source_ms == 0x12abcdef);
    assert(std::memcmp(r.wire(), golden.data(), golden.size()) == 0);
    puts("PASS controller golden frame, fault status and float32 ordering");

    {
        // VT13 F/G/Z key frames are independent of the six-axis source.
        std::array<uint8_t, arm_keys::kFrameSize> key{};
        key[0] = 0xa5;
        key[1] = arm_keys::kFramePayloadLength;
        key[2] = 0;
        key[3] = 7;
        append_CRC8_check_sum(key.data(), 5);
        key[5] = arm_keys::kFrameCommandLow;
        key[6] = arm_keys::kFrameCommandHigh;
        key[7] = arm_keys::kVT13F | arm_keys::kVT13G | arm_keys::kVT13Z;
        key[8] = 0x34;
        key[9] = 0x12;
        append_CRC16_check_sum(key.data(), key.size());
        arm_link::Receiver keys;
        assert(feed(keys, key, 123) == 1);
        assert(keys.key_frames == 1 && keys.frames == 0 && !keys.fresh(123));
        assert(keys.vt13_keys == (arm_keys::kVT13F | arm_keys::kVT13G | arm_keys::kVT13Z));
        assert(keys.key_sequence == 0x1234 && keys.key_ms == 123);
        // A following source frame still parses normally.
        assert(feed(keys, good(55), 130) == 1 && keys.frames == 1 && keys.key_frames == 1);
        std::puts("PASS independent VT13 key frame and source frame interleave");
    }

    for (unsigned split = 0; split <= golden.size(); ++split) {
        arm_link::Receiver t;
        const auto f = good(99);
        for (auto b : {0x55, 0xa5, 0x3c, 0x51, 0xa5}) { t.feed(b, 0); }
        for (unsigned i = 0; i < f.size(); ++i) { t.feed(f[i], i < split ? 1 : 5); }
        assert(t.frames == 1 && t.fresh(5));
        assert(feed(t, good(100), 5) == 1 && t.fresh(5));
    }
    for (unsigned i = 0; i < golden.size(); ++i) {
        arm_link::Receiver t;
        auto bad = good(1);
        bad[i] ^= 1;
        assert(feed(t,bad,0) == 0);
        assert(feed(t,good(2),1) == 1 && t.fresh(1));
    }
    puts("PASS all 70 splits, adjacent frames, 69 single-byte corruptions and resync");

    for (auto index : {32,33,34,63,6}) {
        arm_link::Receiver t;
        assert(feed(t,good(1),20) == 1 && t.fresh(20));
        auto bad = good(2);
        bad[index] ^= 1;
        append_CRC16_check_sum(bad.data(), bad.size());
        feed(t,bad,21);
        assert(!t.fresh(21));
    }
    for (auto offset : {7,39}) {
        auto bad = good(10);
        bad[offset+2] = 0xc0;
        bad[offset+3] = 0x7f;
        append_CRC16_check_sum(bad.data(), bad.size());
        arm_link::Receiver t;
        assert(feed(t,bad,0) == 1 && !t.fresh(0));
    }
    puts("PASS offline, uncalibrated, version, reserved bytes, command and NaN");
    arm_link::Receiver t;
    assert(feed(t,good(0xfffffff0),0xfffffff0) == 1 && t.fresh(0));
    assert(t.fresh(83) && !t.fresh(84));
    assert(feed(t,good(4),100) == 1 && t.fresh(100));
    assert(feed(t,good(4),101) == 1 && !t.fresh(101));
    assert(feed(t,good(3),102) == 1 && !t.fresh(102) && t.stale == 2);
    assert(feed(t,good(5),103) == 1 && t.fresh(103));
    t.disconnect();
    assert(!t.fresh(103));
    for (unsigned i = 0; i < golden.size(); ++i) { t.feed(golden[i], i < 50 ? 104 : 125); }
    assert(t.frames == 5);
    puts("PASS local timeout, tick wrap, duplicate, reversal and partial frame expiry");

    // controller/tests/test_rm26.c, uncalibrated short frame, 16-bit millisecond counter.
    std::array<uint8_t, arm_link::kShortSize> shortFrame{{
        0xa5,0x1e,0,0xa5,0xed,2,3,
        0,0,0x80,0x3f, 0,0,0,0xc0, 0,0,0,0x3f, 0,0,0x40,0x40,
        0,0,0x80,0x40, 0,0,0xa0,0x40, 0,0x3f,0,0x26,0xf0,0xff,0x0d,0xb6
    }};
    // Host-only faults. The C-board capture had masks 0x3f -> 0x3d
    // for 97 and 96 frames. Isolate the mask from the independent flags check.
    {
        arm_link::Receiver rm26Drop;
        auto frame = shortFrame;
        uint32_t ms = 0;
        auto sample = [&](uint8_t mask, uint8_t flags) {
            ms += 40;
            frame[32] = mask;
            frame[33] = flags;
            frame[35] = uint8_t(ms);
            frame[36] = uint8_t(ms >> 8);
            append_CRC16_check_sum(frame.data(), frame.size());
            assert(feed(rm26Drop, frame, ms) == 1);
        };
        sample(0x3f, 0);
        sample(0x3f, 0);
        assert(rm26Drop.transport_fresh(ms) && !rm26Drop.fresh(ms));
        for (unsigned count : {97u, 96u}) {
            sample(0x3f, 1);
            assert(rm26Drop.fresh(ms));
            for (unsigned i = 0; i < count; ++i) {
                sample(0x3d, 1);
                assert(rm26Drop.transport_fresh(ms) && !rm26Drop.fresh(ms));
            }
        }
        sample(0x3f, 1);
        assert(rm26Drop.fresh(ms + 99) && !rm26Drop.fresh(ms + 100));
        assert(rm26Drop.transport_fresh(ms + 159) && !rm26Drop.transport_fresh(ms + 160));
        ms += 160;
        sample(0x3f, 1);
        assert(!rm26Drop.fresh(ms) && !rm26Drop.transport_fresh(ms));
        sample(0x3f, 1);
        assert(rm26Drop.fresh(ms) && rm26Drop.transport_fresh(ms));
        puts("PASS RM26 ID2 dropout, status flags, silence and two-frame recovery");
    }

    arm_link::Receiver mixed;
    assert(feed(mixed,good(120000),0) == 1 && mixed.sample.has_velocity);
    assert(feed(mixed,shortFrame,1) == 1 && !mixed.fresh(1));
    assert(!mixed.sample.has_velocity && mixed.sample.dq[0] == 0 && mixed.sample.q[5] == 5);
    assert(mixed.frameSize() == 39 && mixed.sample.source_ms == 65520);
    shortFrame[33] = 1;
    shortFrame[35] = 24;
    shortFrame[36] = 0;
    append_CRC16_check_sum(shortFrame.data(),shortFrame.size());
    assert(feed(mixed,shortFrame,41) == 1 && mixed.fresh(41));
    assert(feed(mixed,shortFrame,42) == 1 && !mixed.fresh(42));
    assert(feed(mixed,good(120020),43) == 1 && mixed.fresh(43));
    shortFrame[34] = 0;
    shortFrame[35] = 64;
    append_CRC16_check_sum(shortFrame.data(),shortFrame.size());
    assert(feed(mixed,shortFrame,81) == 1 && !mixed.fresh(81));
    assert(mixed.frames_0302 == 4 && mixed.frames_0311 == 2);
    puts("PASS RM26 golden frame, uint16 wrap, missing velocity, mixed clocks and unknown tag");

    arm_link::Receiver reboot;
    feed(reboot, good(30000), 0);
    feed(reboot, good(30040), 40);
    assert(reboot.transport_fresh(199) && !reboot.transport_fresh(200));
    feed(reboot, good(22), 201);
    assert(!reboot.fresh(201) && !reboot.transport_fresh(201));
    feed(reboot, good(62), 241);
    assert(reboot.fresh(241) && reboot.transport_fresh(241));
    feed(reboot, good(62), 281);
    assert(!reboot.transport_fresh(281));
    puts("PASS reboot recovery after gap, duplicates and independent transport health");

    volatile arm::Bus bus{};
    for (unsigned i = 0; i < 6; ++i) assert(arm::node_by_channel[i] == i+1);
    bus.record(0, false, 8, golden.data(), 10);
    bus.record(0, true, 8, golden.data(), 11);
    bus.record(0, false, 1, golden.data(), 12);
    assert(bus.used == 2 && bus.ids[0].frames == 2 && bus.ids[0].last_ms == 12);
    assert(bus.ids[0].bytes[1] == 0 && bus.ids[1].bytes[1] == 0x3c);
    for (unsigned i = 1; i <= 31; ++i) bus.record(i, false, 8, golden.data(), 13);
    assert(bus.frames == 34 && bus.used == 32 && bus.untracked == 1);
    puts("PASS node order, standard/extended split, short DLC and full CAN table");

    volatile dm_query::Survey survey{};
    for (unsigned i = 0; i < 256; ++i) {
        uint8_t d[4]{};
        assert(dm_query::make_request(i, d) == (i >= 1 && i <= 6));
        if (i < 1 || i > 6) continue;
        assert(dm_query::kStatusId == 0x7ff && d[0] == i && !d[1] && d[2] == 0xcc && !d[3]);
        uint8_t reply[8]{uint8_t(i), 0xff, 0xfe, 0xab, 0xcd, 0xef, 25, 26};
        survey.record(i,0x10+i,reply,8,26);
        survey.record(i,0x10+i,reply,4,0);
        survey.record(i+1,0x10+i,reply,8,1);
        survey.record(i,0x10+i,reply,8,1);
        const auto& a = survey.axis[i-1];
        assert(a.count == 1 && a.feedback_id == 0x10+i && a.pos_raw == 65534);
        assert(a.vel_raw == 0xabc && a.torque_raw == 0xdef && a.status == 0);
    }
    assert(survey.mask == 63 && survey.unmatched == 18);
    puts("PASS DM status-only request whitelist, timed 8-byte reply matching and raw values");
}
