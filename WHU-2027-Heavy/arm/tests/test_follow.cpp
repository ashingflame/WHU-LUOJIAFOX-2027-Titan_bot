#include "arm_follow.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
struct Pending {
    uint32_t at;
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
};

struct Fixture {
    arm_follow::Controller ctl;
    uint32_t now = 0;
    uint32_t reads = 0;
    int32_t pos[6];
    uint8_t state[6]{};
    bool silent[6]{};
    bool response = true;
    bool source_frames = true;
    bool source_fresh = true;
    bool force_source = false;
    bool moving = false;
    uint32_t serial = 0, source_ms = 0;
    uint8_t flags = 0, online = 0x3f, keys = 0;
    float q[6]{};
    uint32_t request = 0;
    arm_follow::Tuning tuning = arm_follow::kDefaultTuning;
    Pending pending[64]{};
    unsigned pending_count = 0;

    Fixture() {
        for (unsigned i = 0; i < 6; ++i) {
            const auto& profile = arm_follow::kProfile[i];
            pos[i] = static_cast<int32_t>(
                arm_follow::mapFloat(arm_follow::kFixedInitialRad[i], -profile.pmax,
                                     profile.pmax, 16));
        }
    }

    void schedule(uint32_t at, uint32_t id, const uint8_t* data, uint8_t dlc = 8) {
        assert(pending_count < 64);
        Pending& p = pending[pending_count++];
        p.at = at;
        p.id = id;
        p.dlc = dlc;
        std::memset(p.data, 0, sizeof(p.data));
        for (unsigned i = 0; i < dlc; ++i) p.data[i] = data[i];
    }

    void feedback(unsigned node) {
        if (silent[node - 1] || !response) return;
        uint8_t d[8]{};
        d[0] = static_cast<uint8_t>((state[node - 1] << 4) | node);
        const uint16_t p = static_cast<uint16_t>(pos[node - 1]);
        d[1] = static_cast<uint8_t>(p >> 8);
        d[2] = static_cast<uint8_t>(p);
        const uint16_t vel = 2048, torque = 2048;
        d[3] = static_cast<uint8_t>(vel >> 4);
        d[4] = static_cast<uint8_t>(((vel & 0x0f) << 4) | (torque >> 8));
        d[5] = static_cast<uint8_t>(torque);
        d[6] = 30;
        d[7] = 30;
        schedule(now + 1, node == 4 ? 0x12u : 0x000u, d);
    }

    void deliver() {
        unsigned keep = 0;
        for (unsigned i = 0; i < pending_count; ++i) {
            if (pending[i].at <= now) {
                ctl.rx(now, pending[i].id, pending[i].dlc, pending[i].data);
                ++reads;
            } else {
                pending[keep++] = pending[i];
            }
        }
        pending_count = keep;
    }

    void handle(const arm_follow::Action& a) {
        if (a.type == arm_follow::NoAction) return;
        const unsigned node = a.frame.id;
        if (a.type == arm_follow::Query) {
            const unsigned n = a.frame.data[0];
            (void)node;
            if (n >= 1 && n <= 6) feedback(n);
        } else if (a.type == arm_follow::EnableMotor) {
            if (node >= 1 && node <= 6) {
                state[node - 1] = 1;
                feedback(node);
            }
        } else if (a.type == arm_follow::DisableMotor) {
            if (node >= 1 && node <= 6) {
                state[node - 1] = 0;
                feedback(node);
            }
        } else if (a.type == arm_follow::ClearError) {
            if (node >= 1 && node <= 6) {
                state[node - 1] = 0;
                feedback(node);
            }
        } else if (a.type == arm_follow::Mit) {
            if (node >= 1 && node <= 6 && !silent[node - 1] && state[node - 1] <= 1) {
                state[node - 1] = 1;
                pos[node - 1] = static_cast<int32_t>((a.frame.data[0] << 8) | a.frame.data[1]);
                feedback(node);
            }
        }
    }

    void tick() {
        deliver();
        if (force_source || (source_frames && now % 40 == 0)) {
            ++serial;
            source_ms += 40;
            if (moving) q[0] += 0.05f;
            force_source = false;
        }
        arm_follow::Source s{};
        for (unsigned i = 0; i < 6; ++i) s.q[i] = q[i];
        s.serial = serial;
        s.source_ms = source_ms;
        s.online = online;
        s.flags = flags;
        s.keys = keys;
        s.fresh = source_fresh;
        const auto a = ctl.step(now, s, true, true, request, tuning);
        request = 0;
        handle(a);
        ++now;
    }

    void run(uint32_t ms) {
        for (uint32_t i = 0; i < ms; ++i) tick();
    }

    void run_until_follow(uint32_t limit = 3000) {
        for (uint32_t i = 0; i < limit; ++i) {
            if (ctl.report().phase == arm_follow::Follow) return;
            tick();
        }
        assert(!"follow did not start");
    }

    void force() {
        force_source = true;
    }

    const arm_follow::Report& r() const { return ctl.report(); }
};

void testFrames() {
    const auto q = arm_follow::queryFrame(4);
    assert(q.id == 0x7ffu && q.dlc == 4 && q.data[0] == 4 && q.data[1] == 0 &&
           q.data[2] == 0xcc && q.data[3] == 0);
    const auto on = arm_follow::commandFrame(4, true);
    assert(on.id == 4 && on.dlc == 8 && on.data[7] == 0xfc);
    const auto off = arm_follow::commandFrame(4, false);
    assert(off.id == 4 && off.data[7] == 0xfd);
    const auto clr = arm_follow::clearErrorFrame(4);
    assert(clr.id == 4 && clr.dlc == 8 && clr.data[7] == 0xfb);
    const auto m = arm_follow::mitFrame(1, 0.0f, 0.0f, 50.0f, 2.0f, 0.0f);
    const uint8_t expected[8] = {0x7f, 0xff, 0x7f, 0xf1, 0x99, 0x66, 0x67, 0xff};
    assert(m.id == 1 && m.dlc == 8 && std::memcmp(m.data, expected, 8) == 0);
    puts("PASS DM query/enable/disable/MIT frame encodings");
}

void testEnableAndMapping() {
    Fixture f;
    f.run_until_follow();
    assert(f.r().source_flags == 0); // homed bit deliberately clear
    assert(f.r().enabled == 0x3f);
    assert(f.r().phase == arm_follow::Follow);
    float base[6];
    for (unsigned i = 0; i < 6; ++i) {
        assert(std::fabs(f.r().q_src_zero[i]) < 1e-6f);
        assert(std::fabs(f.r().q_target[i] - arm_follow::kFixedInitialRad[i]) < 0.001f);
        base[i] = f.r().q_target[i];
    }
    // Move every source axis in the same direction. The CSV signs are
    // -1,+1,-1,-1,-1,+1 and the mapping must apply each one.
    for (unsigned i = 0; i < 6; ++i) f.q[i] = 0.2f;
    f.force();
    f.tick();
    // The first tick after the source step must only move by the rate limit.
    assert(std::fabs(f.r().q_target[0] - base[0]) < 0.01f);
    f.run(400);
    const float signs[6] = {-1, 1, -1, -1, -1, 1};
    for (unsigned i = 0; i < 6; ++i) {
        const float want = base[i] + signs[i] * 0.2f;
        assert(std::fabs(f.r().q_target[i] - want) < 0.01f);
    }
    assert(f.r().phase == arm_follow::Follow);
    puts("PASS homed-cleared source enables, holds, then rules-follow with signs");
}

void testFixedStartTarget() {
    Fixture f;
    const unsigned axis = 2; // ID3
    const auto& profile = arm_follow::kProfile[axis];
    f.pos[axis] = static_cast<int32_t>(arm_follow::mapFloat(
        arm_follow::kFixedInitialRad[axis] + 0.02f, -profile.pmax, profile.pmax, 16));
    f.run(2000);
    assert(f.r().phase == arm_follow::Hold || f.r().phase == arm_follow::Follow);
    assert(f.r().enabled == 0x3f);
    for (unsigned i = 0; i < 6; ++i)
        assert(std::fabs(f.r().q_target[i] - arm_follow::kFixedInitialRad[i]) < 0.001f);
    assert(std::fabs(f.ctl.linkDiagnostics().home_target[axis] - arm_follow::kFixedInitialRad[axis]) < 0.001f);
    puts("PASS cold boot inside the start window commands the fixed pose");
}

void testFixedStartGate() {
    Fixture f;
    const unsigned axis = 3; // ID4
    const auto& profile = arm_follow::kProfile[axis];
    f.pos[axis] = static_cast<int32_t>(arm_follow::mapFloat(
        arm_follow::kFixedInitialRad[axis] + arm_follow::kFixedInitialWindowRad + 0.05f,
        -profile.pmax, profile.pmax, 16));
    f.run(3000);
    assert(f.r().phase == arm_follow::Observe);
    assert(f.r().reason == arm_follow::InitialPose);
    assert(f.r().enabled == 0 && f.r().commanded == 0 && f.r().enables == 0);
    assert(f.r().mits == 0);
    f.pos[axis] = static_cast<int32_t>(arm_follow::mapFloat(
        arm_follow::kFixedInitialRad[axis], -profile.pmax, profile.pmax, 16));
    f.run(1500);
    assert(f.r().phase == arm_follow::Hold || f.r().phase == arm_follow::Follow);
    assert(f.r().enabled == 0x3f);
    assert(f.r().reason == arm_follow::Ok);
    puts("PASS cold boot outside the start window stays disabled until the arm returns");
}

void testUnifiedColdStartAdoptsCurrentPose() {
    Fixture f;
    f.ctl.setFixedStartRequired(false);
    f.ctl.reset(0); // the unified app resets the controller on every F press
    const unsigned axis = 3; // ID4
    const auto& profile = arm_follow::kProfile[axis];
    const float measured = arm_follow::kFixedInitialRad[axis] + 0.5f;
    f.pos[axis] = static_cast<int32_t>(
        arm_follow::mapFloat(measured, -profile.pmax, profile.pmax, 16));
    f.run(2000);
    assert(f.r().phase == arm_follow::Hold || f.r().phase == arm_follow::Follow);
    assert(f.r().enabled == 0x3f);
    assert(f.r().reason == arm_follow::Ok);
    assert(std::fabs(f.r().q_target[axis] - measured) < 0.01f);
    assert(std::fabs(f.ctl.linkDiagnostics().home_target[axis]
                     - arm_follow::kFixedInitialRad[axis]) < 0.001f);
    puts("PASS unified F adopts the measured pose; the second F still homes to fixed zero");
}

void testBootDelayNoCan() {
    Fixture f;
    f.run(1000);
    assert(f.r().queries == 0 && f.r().phase == arm_follow::Observe);
    f.run(1000);
    assert(f.r().queries > 0);
    puts("PASS no CAN query is transmitted during the 1.5 s power-up delay");
}

void testAlreadyEnabled() {
    Fixture f;
    f.state[0] = 1;
    const auto& profile = arm_follow::kProfile[0];
    f.pos[0] = static_cast<int32_t>(arm_follow::mapFloat(
        arm_follow::kFixedInitialRad[0] + 0.2f, -profile.pmax, profile.pmax, 16));
    f.run(3000);
    assert(f.r().phase == arm_follow::Hold || f.r().phase == arm_follow::Follow);
    assert(f.r().enabled == 0x3f && f.r().commanded == 0x3f);
    assert(f.r().disables == 0);
    assert(std::fabs(f.r().q_target[0] - (arm_follow::kFixedInitialRad[0] + 0.2f)) < 0.01f);
    assert(std::fabs(f.ctl.linkDiagnostics().home_target[0] - arm_follow::kFixedInitialRad[0]) < 0.001f);
    puts("PASS an already-enabled axis is adopted in place while HOME stays fixed");
}

void testFastAdoptionWithoutSource() {
    Fixture f;
    f.source_frames = false;
    f.source_fresh = false;
    const float measured = arm_follow::kFixedInitialRad[0] + 0.5f;
    f.pos[0] = static_cast<int32_t>(arm_follow::mapFloat(
        measured, -arm_follow::kProfile[0].pmax, arm_follow::kProfile[0].pmax, 16));
    for (unsigned i = 0; i < 6; ++i) f.state[i] = 1;
    f.ctl.adoptImmediately(0);
    f.run(80);
    assert(f.r().phase == arm_follow::Hold);
    assert(f.r().enabled == 0x3f);
    assert(f.r().disables == 0);
    assert(std::fabs(f.r().q_target[0] - measured) < 0.01f);
    f.request = arm_follow::kHomeKey;
    f.run(3500);
    assert(f.r().phase == arm_follow::Hold);
    assert(std::fabs(f.r().q_target[0] - arm_follow::kFixedInitialRad[0]) < 0.001f);
    puts("PASS immediate adoption from powered Teach keeps the measured hold pose and can home");
}

void testStopAndLatch() {
    Fixture f;
    f.run_until_follow();
    f.request = arm_follow::kStopKey;
    f.tick();
    assert(f.r().phase == arm_follow::Home);
    assert(f.r().reason == arm_follow::StopRequest);
    f.run(1500);
    assert(f.r().phase == arm_follow::Fault);
    assert(f.r().reason == arm_follow::StopRequest);
    assert(f.r().disables > 0);
    const uint32_t disables = f.r().disables;
    f.run(200);
    assert(f.r().phase == arm_follow::Fault);
    assert(f.r().disables > disables);
    puts("PASS debugger STOP homes then disables every owned motor and never auto-recovers");
}

void testManualHome() {
    Fixture f;
    f.run_until_follow();
    const auto& d = f.ctl.linkDiagnostics();
    assert(d.home_ready == 1 && d.home_to_fault == 0);
    const float home = d.home_target[0];
    f.q[0] = 0.3f;
    f.run(800);
    f.request = arm_follow::kHomeKey;
    f.tick();
    assert(f.r().phase == arm_follow::Home);
    assert(f.r().reason == arm_follow::HomeRequest);
    f.run(3000);
    assert(f.r().phase == arm_follow::Hold);
    assert(std::fabs(f.r().q_target[0] - home) < 0.001f);
    assert(d.home_to_fault == 0 && d.home_reason == arm_follow::HomeRequest);
    puts("PASS manual HOME returns to the boot pose and holds there while the hand is elsewhere");
}

void testFaultHomes() {
    Fixture f;
    f.run_until_follow();
    f.q[0] = 0.3f;
    f.run(500);
    f.state[0] = 8;
    f.run(3000);
    assert(f.r().phase == arm_follow::Fault);
    assert(f.r().reason == arm_follow::FeedbackTimeout);
    assert(f.r().disables > 0);
    assert(f.ctl.linkDiagnostics().home_to_fault == 1);
    puts("PASS a Follow motor fault attempts home before the final disable");
}

void testControllerReset() {
    Fixture f;
    f.run_until_follow();
    f.keys = arm_follow::kResetKeyMask;
    f.tick();
    assert(f.r().phase == arm_follow::Observe);
    assert(f.r().enabled == 0);
    const auto& d = f.ctl.linkDiagnostics();
    assert(d.source_keys == arm_follow::kResetKeyMask);
    f.run(3000);
    assert(f.r().phase == arm_follow::Hold || f.r().phase == arm_follow::Follow);
    assert(f.r().enabled == 0x3f);
    puts("PASS controller key bit7 performs a soft reset and re-adopts the arm");
}

void testDisableKey() {
    Fixture f;
    f.run_until_follow();
    f.request = arm_follow::kDisableKey;
    f.tick();
    assert(f.r().phase == arm_follow::Fault);
    assert(f.r().reason == arm_follow::StopRequest);
    puts("PASS DISA key is an immediate hard disable");
}

void testClearDriveFault() {
    Fixture f;
    f.state[0] = 8;
    f.run(3000);
    assert(f.r().enabled == 0x3f);
    assert(f.r().phase == arm_follow::Hold || f.r().phase == arm_follow::Follow);
    puts("PASS a latched drive fault is cleared and the arm still enables");
}

void testSourceFaults() {
    {
        Fixture f;
        f.run_until_follow();
        f.q[0] = 1.0f;
        f.force();
        f.tick();
        assert(f.r().phase == arm_follow::Hold);
        assert(f.r().enabled == 0x3f);
    }
    {
        Fixture f;
        f.run_until_follow();
        f.flags = 1;
        f.force();
        f.tick();
        assert(f.r().phase == arm_follow::Follow);
        assert(f.r().enabled == 0x3f);
    }
    {
        Fixture f;
        f.run_until_follow();
        f.source_frames = false; // still fresh, but no advancing timestamp
        f.run(120);
        assert(f.r().phase == arm_follow::Hold);
        assert(f.r().enabled == 0x3f);
    }
    {
        Fixture f;
        f.run_until_follow();
        f.silent[2] = true;
        f.run(40);
        assert(f.r().phase == arm_follow::Home);
        assert(f.r().reason == arm_follow::FeedbackTimeout);
        f.run(3000);
        assert(f.r().phase == arm_follow::Fault);
        assert(f.r().reason == arm_follow::FeedbackTimeout);
    }
    puts("PASS source jump/reset/timeout fall back to hold; feedback loss tries home then faults");
}

void testSourceAbsent() {
    Fixture f;
    f.source_fresh = false;
    f.online = 0;
    f.run(3000);
    assert(f.r().phase == arm_follow::Hold);
    assert(f.r().enabled == 0x3f);
    assert(f.r().source_valid == 0);
    puts("PASS six motors enable and hold with no main-controller stream");
}

void testMovingSourceDoesNotFollow() {
    Fixture f;
    f.moving = true;
    f.run(2500);
    assert(f.r().phase == arm_follow::Hold);
    assert(f.r().enabled == 0x3f);
    puts("PASS a moving hand enables the arm but does not enter follow");
}

void testRecovery() {
    Fixture f;
    f.run_until_follow();
    f.q[0] = 0.12f;
    f.run(600);
    const float held = f.r().q_target[0];
    const auto& d = f.ctl.linkDiagnostics();
    assert(d.references == 1 && d.holds == 0);
    f.source_frames = false;
    f.force();
    f.tick();
    f.run(100);
    assert(f.r().phase == arm_follow::Follow);
    f.run(200);
    assert(f.r().phase == arm_follow::Hold && !f.r().source_valid);
    assert(d.holds == 1 && d.last_reason == arm_follow::SourceTimeout);
    assert(d.late_intervals == 1 && f.r().source_age == 0xffffffffu);
    f.q[0] += 0.1f;
    f.source_frames = true;
    f.run(700);
    assert(d.hand_mismatch == 0 && d.resumes == 1 && d.references == 1);
    assert(f.r().phase == arm_follow::Follow);
    assert(std::fabs(f.r().q_src_zero[0]) < 1e-6f);
    assert(std::fabs(f.r().q_target[0] - (held - 0.1f)) < 0.01f);
    f.flags = 1;
    f.run(500);
    f.flags = 0;
    f.run(500);
    assert(d.reference_changed && f.r().phase == arm_follow::Follow);
    assert(d.references == 1 && f.r().source_valid == 1);
    puts("PASS source hold keeps the original mapping and catches up a small hand motion");
}

void testResumeDeviation() {
    Fixture f;
    f.run_until_follow();
    const auto& d = f.ctl.linkDiagnostics();
    f.source_frames = false;
    f.force();
    f.tick();
    f.run(300);
    assert(f.r().phase == arm_follow::Hold);
    const float held = f.r().q_target[0];
    f.q[0] += 0.8f;
    f.source_frames = true;
    f.run(700);
    assert(f.r().phase == arm_follow::Hold);
    assert((d.hand_mismatch & 1u) != 0);
    assert(std::fabs(f.r().q_target[0] - held) < 0.001f);
    f.q[0] = 0.2f;
    f.run(700);
    assert(f.r().phase == arm_follow::Follow);
    assert(d.references == 1 && d.resumes == 1);
    puts("PASS a large hold deviation waits for realignment; small deviation resumes");
}

void testHoldTelemetry() {
    Fixture f;
    f.run_until_follow();
    f.online = 61;
    f.tick();
    f.online = 63;
    for (int i=0; i<700; ++i) {
        // Keep fresh feedback but force node 1 away from its commanded position.
        for (unsigned j=0; j<f.pending_count; ++j) {
            if ((f.pending[j].data[0] & 15u) == 1) f.pending[j].data[1] = 0x90;
        }
        f.tick();
    }
    const auto& d = f.ctl.linkDiagnostics();
    assert(d.last_reason == arm_follow::SourceState);
    assert(d.tracking_error[0] < -1.0f && d.torque_raw[0] == 2048 && d.velocity_raw[0] == 2048);
    assert(d.references == 1 && d.resumes == 1);
    puts("PASS independent tracking error telemetry; hand tolerance is a resume guard, not a permanent lock");
}

void testHomeHoldTimeout() {
    Fixture f;
    f.source_frames = false;
    f.source_fresh = false;
    f.state[0] = 1;
    const auto& profile = arm_follow::kProfile[0];
    // An adopted axis can be far from the fixed pose; HOME then takes longer
    // than kHomeTimeoutMs. The hold-only HOME path must not turn a timeout into
    // an unintended disable.
    f.pos[0] = static_cast<int32_t>(arm_follow::mapFloat(
        10.5f, -profile.pmax, profile.pmax, 16));
    f.run(2000);
    assert(f.r().phase == arm_follow::Hold && f.r().enabled == 0x3f);
    f.request = arm_follow::kHomeKey;
    f.run(31000);
    assert(f.r().phase != arm_follow::Fault);
    assert(f.r().disables == 0);
    assert(f.r().q_target[0] > arm_follow::kFixedInitialRad[0] + 1.0f);
    puts("PASS hold-only HOME timeout keeps torque instead of disabling");
}

void testReportLayout() {
    assert(sizeof(arm_follow::Report) == 80 * 4);
    assert(arm_follow::kProfile[0].sign == -1 && arm_follow::kProfile[1].sign == 1);
    for (unsigned i = 0; i < 6; ++i) {
        assert(arm_follow::kDefaultTuning.kp[i] == (i < 4 ? 30.0f : 100.0f));
        const float expected_kd[6] = {1.5f, 1.5f, 1.0f, 1.0f, 2.0f, 2.0f};
        assert(arm_follow::kDefaultTuning.kd[i] == expected_kd[i]);
    }
    puts("PASS report layout, configured signs and per-axis damping gains");
}
} // namespace

int main() {
    testFrames();
    testBootDelayNoCan();
    testEnableAndMapping();
    testFixedStartTarget();
    testFixedStartGate();
    testUnifiedColdStartAdoptsCurrentPose();
    testAlreadyEnabled();
    testFastAdoptionWithoutSource();
    testStopAndLatch();
    testManualHome();
    testFaultHomes();
    testControllerReset();
    testDisableKey();
    testClearDriveFault();
    testSourceFaults();
    testSourceAbsent();
    testMovingSourceDoesNotFollow();
    testRecovery();
    testResumeDeviation();
    testHoldTelemetry();
    testHomeHoldTimeout();
    testReportLayout();
    return 0;
}
