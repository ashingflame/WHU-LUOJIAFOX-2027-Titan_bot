#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

// Joint-space isomorphic follow for the six DM motors on arm CAN1.
//
// The source is the custom six-axis controller. Its "homed" flag is not
// required: this version takes a fresh relative zero at the instant follow
// starts. The source still has to be online, advancing, finite and free of
// the reported fault bit. Enable, hold and follow are automatic after a
// stationary preflight; every fault latches and sends disable to the motors
// this image enabled.
namespace arm_follow {
constexpr unsigned kAxes = 6;
constexpr uint32_t kStopKey = 0x53544F50u; // debugger write: "STOP" -> home, then disable
constexpr uint32_t kHomeKey = 0x484F4D45u; // debugger write: "HOME" -> home and hold
constexpr uint32_t kDisableKey = 0x44495341u; // debugger write: "DISA" -> immediate disable
constexpr uint8_t kResetKeyMask = 0x80u; // controller key_data bit7: soft reset

enum Phase : uint32_t { Observe = 0, Enable = 1, Hold = 2, Follow = 3, Fault = 4, Home = 5 };
enum Reason : uint32_t {
    Ok = 0, SourceTimeout, SourceState, SourceJump, SourceReset, Bus,
    FeedbackTimeout, DriveState, Temperature, EnableTimeout, Timing, Tx, StopRequest,
    HomeRequest, InitialPose
};

// PMAX/VMAX/TMAX are the DMTool values in docs/六轴对照.csv. sign is the
// user-confirmed hand-to-arm direction. The old arm's M5/M6 wrist was a
// differential mechanism; whether the new wrist is also differential has
// not been verified. Do not add a wrist mix until that is measured.
struct Profile {
    float pmax, vmax, tmax;
    int8_t sign;
};
static const Profile kProfile[kAxes] = {
    {12.5f,  30.0f,  10.0f, -1}, // node 1, end
    {12.5f,  30.0f,  10.0f,  1},
    {12.5f,  30.0f,  10.0f, -1},
    {12.566f, 50.0f,   5.0f, -1},
    {12.566f, 20.0f, 120.0f, -1},
    {12.566f, 20.0f, 120.0f,  1}, // node 6, base
};

// Runtime-tunable from SWD for Follow. 2027-01-02 trial:
// IDs 1-4 Kp30, IDs 5-6 Kp100; per-axis damping trial from the MuJoCo
// margin19 study: Kd 1.5, 1.5, 1, 1, 2, 2. These are load-dependent trial
// values, not fixed manufacturer data; Kd must stay nonzero for position
// control. filter is a per-millisecond first-order source filter coefficient.
struct Tuning {
    float kp[kAxes];
    float kd[kAxes];
    float max_rate;
    float filter;
};
static const Tuning kDefaultTuning = {
    {30.0f, 30.0f, 30.0f, 30.0f, 100.0f, 100.0f},
    {1.5f, 1.5f, 1.0f, 1.0f, 2.0f, 2.0f},
    0.5f,
    0.08f,
};

// Fixed cold-boot hold pose measured with all six drivers disabled on
// 2027-01-02 02:16 local. The corresponding 16-bit encoder codes in node
// order 1..6 were 27627, 34435, 35232, 34984, 38495, 38843. A cold boot
// refuses to enable until every axis is within kFixedInitialWindowRad of
// this pose; an axis already enabled by a previous session is adopted in
// place to avoid a sudden move across an MCU-only reset.
constexpr float kFixedInitialRad[kAxes] = {
    -1.9609747f, 0.6361103f, 0.9401464f,
    0.8500051f, 2.1964369f, 2.3298912f,
};
constexpr float kFixedInitialWindowRad = 0.03f;

// Separate telemetry so the 80-word Report ABI remains unchanged.
struct LinkDiagnostics {
    uint32_t holds, resumes, references, last_hold_ms, last_reason;
    uint32_t source_gap_ms, max_gap_ms, late_intervals, jump_mask;
    uint32_t hand_mismatch, reference_changed;
    // Signed target minus position in rad, plus raw 12-bit drive feedback.
    float tracking_error[kAxes];
    uint32_t torque_raw[kAxes], velocity_raw[kAxes];
    // Session home: the target pose captured when all six axes first enter Hold.
    uint32_t home_ready, home_to_fault, home_reason;
    float home_target[kAxes];
    uint32_t source_keys;
};

struct Source {
    float q[kAxes];
    uint32_t serial;
    uint32_t source_ms;
    uint8_t online;
    uint8_t flags;
    uint8_t keys;
    bool fresh; // receiver says the source timestamp is advancing
};

struct Frame {
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
};

enum ActionType : uint8_t { NoAction, Query, EnableMotor, DisableMotor, ClearError, Mit };

struct Action {
    ActionType type;
    Frame frame;
};

struct Motor {
    uint32_t seen_ms;
    uint32_t quiet_since;
    uint16_t pos, vel, torque;
    uint8_t state, t_mos, t_rotor, error_code;
    bool seen, error;
};

// SWD-readable snapshot. Do not reorder without updating arm/follow_view.py.
struct Report {
    uint32_t now, phase, reason, source_ms, source_age, source_flags, source_online, source_valid;
    uint32_t enabled, seen, commanded, enable_index, enable_wait;
    uint32_t queries, enables, mits, disables, tx_fail, rx_frames;
    float q_src[kAxes], q_src_zero[kAxes], q_target[kAxes], q_pos[kAxes], kp[kAxes], kd[kAxes];
    uint32_t motor_state[kAxes], motor_age[kAxes], motor_temp[kAxes], motor_error_code[kAxes];
    uint32_t motor_error_mask;
};
static_assert(sizeof(Report) == 80 * 4, "SWD follow report layout");

inline uint16_t mapFloat(float value, float lo, float hi, unsigned bits) {
    if (!std::isfinite(value)) return 0;
    if (value < lo) value = lo;
    if (value > hi) value = hi;
    const uint32_t top = (1u << bits) - 1u;
    return static_cast<uint16_t>((value - lo) * static_cast<float>(top) / (hi - lo));
}

inline float decodePosition(uint16_t raw, const Profile& p) {
    return static_cast<float>(raw) * (2.0f * p.pmax) / 65535.0f - p.pmax;
}

inline Frame queryFrame(unsigned node) {
    Frame f{};
    f.id = 0x7ffu;
    f.dlc = 4;
    f.data[0] = static_cast<uint8_t>(node);
    f.data[2] = 0xccu;
    return f;
}

inline Frame commandFrame(unsigned node, bool enable) {
    Frame f{};
    f.id = node;
    f.dlc = 8;
    for (unsigned i = 0; i < 8; ++i) f.data[i] = 0xffu;
    f.data[7] = enable ? 0xfcu : 0xfdu;
    return f;
}

inline Frame clearErrorFrame(unsigned node) {
    Frame f{};
    f.id = node;
    f.dlc = 8;
    for (unsigned i = 0; i < 8; ++i) f.data[i] = 0xffu;
    f.data[7] = 0xfbu;
    return f;
}

inline Frame mitFrame(unsigned node, float position, float velocity, float kp, float kd,
                      float torque) {
    const Profile& p = kProfile[node - 1];
    const uint16_t position_raw = mapFloat(position, -p.pmax, p.pmax, 16);
    const uint16_t velocity_raw = mapFloat(velocity, -p.vmax, p.vmax, 12);
    const uint16_t kp_raw = mapFloat(kp, 0.0f, 500.0f, 12);
    const uint16_t kd_raw = mapFloat(kd, 0.0f, 5.0f, 12);
    const uint16_t torque_raw = mapFloat(torque, -p.tmax, p.tmax, 12);
    Frame f{};
    f.id = node;
    f.dlc = 8;
    f.data[0] = static_cast<uint8_t>(position_raw >> 8);
    f.data[1] = static_cast<uint8_t>(position_raw);
    f.data[2] = static_cast<uint8_t>(velocity_raw >> 4);
    f.data[3] = static_cast<uint8_t>(((velocity_raw & 0x0fu) << 4) | (kp_raw >> 8));
    f.data[4] = static_cast<uint8_t>(kp_raw);
    f.data[5] = static_cast<uint8_t>(kd_raw >> 4);
    f.data[6] = static_cast<uint8_t>(((kd_raw & 0x0fu) << 4) | (torque_raw >> 8));
    f.data[7] = static_cast<uint8_t>(torque_raw);
    return f;
}

class Controller {
public:
    Controller() { reset(0); }
    // Legacy Follow builds keep the historical cold-start gate. The unified
    // image disables it so F can adopt the measured pose without moving.
    void setFixedStartRequired(bool required) { fixed_start_required_ = required; }
    // A handover from powered Teach playback must not leave the drives without
    // a fresh MIT command for the full 1.5 s power-up query delay. Querying all
    // six axes at 1 ms instead of 4 ms keeps the takeover gap short.
    void adoptImmediately(uint32_t now) {
        boot_until_ = now;
        next_query_ = now;
        query_period_ms_ = 1;
    }
    void reset(uint32_t now) {
        const bool fixed_start_required = fixed_start_required_;
        std::memset(this, 0, sizeof(*this));
        fixed_start_required_ = fixed_start_required;
        query_period_ms_ = kQueryPeriodMs;
        phase_ = Observe;
        last_step_ = now;
        next_query_ = now;
        enable_next_ms_ = now;
        next_mit_ms_ = now;
        boot_until_ = now + kBootDelayMs;
        tuning_ = kDefaultTuning;
    }

    // The application calls this for each received classic standard 8-byte
    // frame. Other identifiers and malformed frames are ignored.
    void rx(uint32_t now, uint32_t id, uint32_t dlc, const uint8_t* data) {
        if (dlc != 8 || data == nullptr) return;
        const unsigned node = data[0] & 0x0fu;
        if (node < 1 || node > kAxes) return;
        if (id != (node == 4 ? 0x12u : 0x000u)) return;
        Motor& m = motor_[node - 1];
        if (data[1] == 0 && (data[2] == 0x33u || data[2] == 0x55u || data[2] == 0xaau)) {
            m.error = true;
            m.error_code = data[2];
            m.seen_ms = now;
            m.seen = true;
            m.quiet_since = now;
            ++rx_frames_;
            return;
        }
        const bool first = !m.seen;
        const bool old_state_zero = m.state == 0;
        const uint16_t old_pos = m.pos;
        const uint16_t pos = static_cast<uint16_t>((data[1] << 8) | data[2]);
        m.seen_ms = now;
        m.seen = true;
        m.error = false;
        m.error_code = 0;
        m.state = static_cast<uint8_t>(data[0] >> 4);
        m.vel = static_cast<uint16_t>((data[3] << 4) | (data[4] >> 4));
        m.torque = static_cast<uint16_t>(((data[4] & 0x0fu) << 8) | data[5]);
        m.t_mos = data[6];
        m.t_rotor = data[7];
        const bool still = m.state == 0 && m.vel >= 2048u - 8u && m.vel <= 2048u + 8u
                           && m.t_mos < 60u && m.t_rotor < 60u
                           && (first || (!old_state_zero)
                               || static_cast<unsigned>(pos >= old_pos ? pos - old_pos
                                                                       : old_pos - pos) <= 4u);
        if (first || !still) m.quiet_since = now;
        m.pos = pos;
        ++rx_frames_;
    }

    Action step(uint32_t now, const Source& source, bool bus_ok, bool tx_ready,
                uint32_t request, const Tuning& tuning) {
        Action action{};
        applyTuning(tuning);
        const bool reset_key = (source.keys & kResetKeyMask) != 0
                               && (last_keys_ & kResetKeyMask) == 0;
        last_keys_ = source.keys;
        if (reset_key) {
            reset(now);
            last_keys_ = source.keys;
        }
        if (request == kDisableKey) {
            enterFaultDirect(StopRequest);
        } else if (request == kStopKey) {
            if (phase_ == Home) {
                home_to_fault_ = true;
            } else if (home_ready_ && (phase_ == Hold || phase_ == Follow)) {
                enterHome(now, StopRequest, true);
            } else if (phase_ != Fault) {
                enterFaultDirect(StopRequest);
            }
        } else if (request == kHomeKey) {
            if (home_ready_ && (phase_ == Hold || phase_ == Follow))
                enterHome(now, HomeRequest, false);
        } else if (phase_ != Fault && phase_ != Home && now - last_step_ > 20u) {
            enterFault(Timing, now);
        }
        last_step_ = now;

        consumeSource(now, source);

        if (phase_ != Observe && phase_ != Fault && phase_ != Home && !bus_ok)
            enterFault(Bus, now);

        if (phase_ == Fault) action = faultAction(now, bus_ok, tx_ready);
        else if (phase_ == Observe) action = observeAction(now, bus_ok, tx_ready);
        else if (phase_ == Enable) action = enableAction(now, tx_ready);
        else if (phase_ == Hold) action = holdAction(now, tx_ready);
        else if (phase_ == Follow) action = followAction(now, tx_ready);
        else action = homeAction(now, tx_ready);
        fillReport(now, source);
        return action;
    }

    void txFailed(uint32_t now) {
        ++tx_fail_;
        if (phase_ == Enable || phase_ == Hold || phase_ == Follow) enterFault(Tx, now);
    }

    const Report& report() const { return report_; }
    const LinkDiagnostics& linkDiagnostics() const { return diag_; }

private:
    static constexpr uint32_t kObserveQuietMs = 300;
    static constexpr uint32_t kBootDelayMs = 1500;
    static constexpr uint32_t kHoldMs = 200;
    static constexpr uint32_t kSourceTimeoutMs = 100;
    static constexpr uint32_t kFeedbackTimeoutMs = 20;
    static constexpr uint32_t kQueryPeriodMs = 4;
    static constexpr uint32_t kEnableRetryMs = 16;
    static constexpr uint32_t kEnableTimeoutMs = 60;
    static constexpr float kSourceQuietRad = 0.01f;
    static constexpr float kSourceJumpRad = 0.5f;
    // Communication hold keeps the original mapping. A small movement during
    // the hold is caught up at max_rate; a larger disagreement must be
    // re-aligned by the operator before Follow resumes.
    static constexpr float kResumeDeviationRad = 0.5f;
    static constexpr float kHomeRateRadS = 0.2f;
    static constexpr uint32_t kHomeTimeoutMs = 30000;
    static constexpr uint32_t kHomeSettleMs = 300;

    // A fault that happens after the first Hold gets one best-effort return to
    // the fixed home before the final disable. Stop and explicit HOME use the
    // same path; a motor/CAN failure cannot guarantee arrival.
    void enterFault(Reason reason, uint32_t now) {
        if (phase_ == Fault || phase_ == Home) return;
        if (home_ready_ && (phase_ == Hold || phase_ == Follow)
            && (reason == DriveState || reason == Temperature || reason == Bus
                || reason == Tx || reason == FeedbackTimeout || reason == Timing)) {
            enterHome(now, reason, true);
            return;
        }
        enterFaultDirect(reason);
    }

    void enterFaultDirect(Reason reason) {
        if (phase_ == Fault) return;
        phase_ = Fault;
        reason_ = static_cast<uint32_t>(reason);
    }

    void enterHome(uint32_t now, Reason reason, bool to_fault) {
        if (phase_ == Fault || !home_ready_) {
            enterFaultDirect(reason);
            return;
        }
        phase_ = Home;
        reason_ = static_cast<uint32_t>(reason);
        home_reason_ = reason;
        home_to_fault_ = to_fault;
        home_start_ = now;
        home_settle_since_ = 0;
        last_target_ms_ = now;
        next_mit_ms_ = now;
    }

    void applyTuning(const Tuning& t) {
        Tuning v = t;
        for (unsigned i = 0; i < kAxes; ++i) {
            if (!std::isfinite(v.kp[i]) || v.kp[i] < 0.0f || v.kp[i] > 500.0f)
                v.kp[i] = kDefaultTuning.kp[i];
            if (!std::isfinite(v.kd[i]) || v.kd[i] < 0.0f || v.kd[i] > 5.0f)
                v.kd[i] = kDefaultTuning.kd[i];
        }
        if (!std::isfinite(v.max_rate) || v.max_rate <= 0.0f || v.max_rate > 3.0f)
            v.max_rate = kDefaultTuning.max_rate;
        if (!std::isfinite(v.filter) || v.filter <= 0.0f || v.filter > 1.0f)
            v.filter = kDefaultTuning.filter;
        tuning_ = v;
    }

    bool sourceStateValid(const Source& s) const {
        if (s.online != 0x3fu || s.flags > 3u) return false;
        for (unsigned i = 0; i < kAxes; ++i)
            if (!std::isfinite(s.q[i])) return false;
        return true;
    }

    void consumeSource(uint32_t now, const Source& s) {
        source_fresh_ = s.fresh;
        source_state_ok_ = sourceStateValid(s);
        source_reason_ = Ok;
        if (!s.fresh || !source_state_ok_) {
            source_reason_ = s.fresh ? SourceState : SourceTimeout;
            source_seen_ = source_ok_ = false;
            source_quiet_since_ = now;
            // Do not reuse a rejected sample if the transport flag recovers.
            last_serial_ = s.serial;
            have_serial_ = true;
            return;
        }
        const bool incoming = !have_serial_ || s.serial != last_serial_;
        const uint32_t gap = now - last_source_ms_;
        const bool late = source_seen_ && gap > kSourceTimeoutMs;
        if (late) {
            source_seen_ = false;
            source_quiet_since_ = now;
            ++diag_.late_intervals;
        }
        if (!incoming) {
            if (!source_seen_) {
                source_reason_ = SourceTimeout;
                source_ok_ = false;
            }
            return;
        }
        const bool contiguous = source_seen_;
        if (have_sample_) {
            diag_.source_gap_ms = gap;
            if (gap > diag_.max_gap_ms) diag_.max_gap_ms = gap;
        }
        have_sample_ = have_serial_ = source_seen_ = true;
        const bool changed = contiguous && ((s.flags ^ source_flags_) & 1u);
        if (!contiguous || changed) source_quiet_since_ = now;
        uint32_t jumps = 0;
        for (unsigned i = 0; i < kAxes; ++i) {
            const float delta = std::fabs(s.q[i] - last_q_[i]);
            if (contiguous && delta > kSourceJumpRad) jumps |= 1u << i;
            if (delta > kSourceQuietRad && phase_ != Follow) source_quiet_since_ = now;
            last_q_[i] = s.q[i];
        }
        last_serial_ = s.serial;
        last_source_ms_ = now;
        source_flags_ = s.flags;
        if (diag_.references && (s.flags & 1u) != homed_ref_) diag_.reference_changed = 1;
        if (late) source_reason_ = SourceTimeout;
        else if (jumps) {
            diag_.jump_mask = jumps;
            source_reason_ = SourceJump;
        }
        source_ok_ = source_reason_ == Ok;
        if (!source_ok_) source_quiet_since_ = now;
    }

    bool motorFresh(const Motor& m, uint32_t now) const {
        return m.seen && now - m.seen_ms <= kFeedbackTimeoutMs;
    }

    bool allMotors(uint32_t now, uint8_t state) const {
        for (unsigned i = 0; i < kAxes; ++i) {
            if (!motorFresh(motor_[i], now) || motor_[i].state != state || motor_[i].error)
                return false;
        }
        return true;
    }

    bool motorStill(const Motor& m, uint32_t now) const {
        if (!m.seen || now - m.seen_ms > 60u || m.error || m.state > 1
            || m.t_mos >= 60u || m.t_rotor >= 60u) {
            return false;
        }
        // A motor already enabled by the previous session is adopted at its
        // current position instead of being treated as a foreign fault.
        if (m.state == 1) return true;
        return now - m.quiet_since >= kObserveQuietMs;
    }

    bool atFixedInitialPose() const {
        for (unsigned i = 0; i < kAxes; ++i) {
            if (std::fabs(decodePosition(motor_[i].pos, kProfile[i]) - kFixedInitialRad[i])
                > kFixedInitialWindowRad) {
                return false;
            }
        }
        return true;
    }

    Action observeAction(uint32_t now, bool bus_ok, bool tx_ready) {
        Action action{};
        bool drive_error = false;
        for (unsigned i = 0; i < kAxes; ++i) {
            const Motor& m = motor_[i];
            if (!m.seen || now - m.seen_ms > 60u) continue;
            if (m.state > 1 || m.error) drive_error = true;
        }
        if (drive_error) {
            if (!drive_error_since_) drive_error_since_ = now;
            if (now - drive_error_since_ > 5000u) {
                enterFault(DriveState, now);
                return action;
            }
            if (tx_ready && now - last_clear_ms_ >= 250u) {
                for (unsigned k = 0; k < kAxes; ++k) {
                    const unsigned node = (clear_node_ + k) % kAxes;
                    const Motor& m = motor_[node];
                    if (m.seen && now - m.seen_ms <= 60u && (m.state > 1 || m.error)) {
                        action.type = ClearError;
                        action.frame = clearErrorFrame(node + 1);
                        clear_node_ = (node + 1) % kAxes;
                        last_clear_ms_ = now;
                        return action;
                    }
                }
            }
        } else {
            drive_error_since_ = 0;
        }
        if (now >= boot_until_ && now >= next_query_ && tx_ready) {
            action.type = Query;
            action.frame = queryFrame(query_node_ + 1);
            ++queries_;
            query_node_ = (query_node_ + 1) % kAxes;
            next_query_ = now + query_period_ms_;
        }
        bool ready = bus_ok && now >= boot_until_ && !drive_error;
        for (unsigned i = 0; i < kAxes; ++i) ready = ready && motorStill(motor_[i], now);
        if (!ready) return action;
        bool any_enabled = false;
        for (unsigned i = 0; i < kAxes; ++i)
            if (motor_[i].state == 1) any_enabled = true;
        // A cold boot starts with all axes disabled. The legacy images then
        // require the fixed start pose; the unified image can adopt the
        // measured pose because its F workflow is "enable here, return on the
        // second F". Axes already enabled by a previous session are always
        // adopted in place so an MCU-only reset cannot pull the arm elsewhere.
        fixed_start_ = fixed_start_required_ && !any_enabled;
        if (fixed_start_ && !atFixedInitialPose()) {
            reason_ = InitialPose;
            return action;
        }
        if (reason_ == InitialPose) reason_ = Ok;
        // Take ownership of axes that were already enabled, or of every axis
        // when the cold-start fixed-pose gate is disabled. Their current
        // feedback becomes the MIT hold target, so enabling never commands a
        // jump toward the fixed software zero.
        enabled_ = 0;
        commanded_ = 0;
        for (unsigned i = 0; i < kAxes; ++i) {
            if (motor_[i].state == 1) {
                enabled_ |= 1u << i;
                commanded_ |= 1u << i;
            }
            hold_target_[i] = fixed_start_
                ? kFixedInitialRad[i]
                : decodePosition(motor_[i].pos, kProfile[i]);
        }
        phase_ = Enable;
        enable_node_ = 0;
        enable_wait_ = false;
        enable_attempts_ = 0;
        enable_next_ms_ = now;
        next_enable_mit_ms_ = now;
        enable_mit_node_ = 0;
        return action;
    }

    Action enableAction(uint32_t now, bool tx_ready) {
        Action action{};
        while (enable_node_ < kAxes && (enabled_ & (1u << enable_node_))) {
            ++enable_node_;
            enable_wait_ = false;
            enable_attempts_ = 0;
            enable_next_ms_ = now;
        }
        if (enable_node_ >= kAxes) {
            for (unsigned i = 0; i < kAxes; ++i) {
                // HOME always returns to the fixed pose. target_ must start at
                // the actual hold pose so a HOME from the first Hold ramps from
                // the measured position instead of from zero.
                home_target_[i] = kFixedInitialRad[i];
                target_[i] = hold_target_[i];
            }
            home_ready_ = true;
            hold_locked_ = false;
            phase_ = Hold;
            hold_start_ = now;
            mit_node_ = enable_mit_node_;
            next_mit_ms_ = now;
            return action;
        }
        Motor& m = motor_[enable_node_];
        bool retried_or_sent = false;
        if (enable_wait_) {
            if (m.seen && m.state == 1 && !m.error && motorFresh(m, now)) {
                enabled_ |= 1u << enable_node_;
                hold_target_[enable_node_] = fixed_start_
                    ? kFixedInitialRad[enable_node_]
                    : decodePosition(m.pos, kProfile[enable_node_]);
                enable_wait_ = false;
                ++enable_node_;
                enable_attempts_ = 0;
                enable_next_ms_ = now + 2u;
            } else if (m.seen && (m.state > 1 || m.error)) {
                enterFault(DriveState, now);
                return action;
            } else if (now - enable_start_ > kEnableTimeoutMs) {
                enterFault(EnableTimeout, now);
                return action;
            } else if (now - enable_try_ms_ >= kEnableRetryMs) {
                if (enable_attempts_ >= 2) {
                    enterFault(EnableTimeout, now);
                    return action;
                }
                if (!tx_ready) return action;
                action.type = EnableMotor;
                action.frame = commandFrame(enable_node_ + 1, true);
                ++enables_;
                commanded_ |= 1u << enable_node_;
                enable_attempts_++;
                enable_try_ms_ = now;
                retried_or_sent = true;
                return action;
            }
        } else if (now >= enable_next_ms_) {
            if (!tx_ready) return action;
            action.type = EnableMotor;
            action.frame = commandFrame(enable_node_ + 1, true);
            ++enables_;
            commanded_ |= 1u << enable_node_;
            enable_wait_ = true;
            enable_attempts_ = 1;
            enable_start_ = now;
            enable_try_ms_ = now;
            retried_or_sent = true;
            return action;
        }
        if (!retried_or_sent && tx_ready && enabled_ != 0 && now >= next_enable_mit_ms_) {
            for (unsigned k = 0; k < kAxes; ++k) {
                const unsigned node = (enable_mit_node_ + k) % kAxes;
                if (!(enabled_ & (1u << node))) continue;
                action.type = Mit;
                action.frame = mitFrame(node + 1, hold_target_[node], 0.0f, tuning_.kp[node],
                                        tuning_.kd[node], 0.0f);
                ++mits_;
                enable_mit_node_ = (node + 1) % kAxes;
                next_enable_mit_ms_ = now + 1u;
                break;
            }
        }
        return action;
    }

    Action holdAction(uint32_t now, bool tx_ready) {
        Action action{};
        if (!allMotors(now, 1) && now - hold_start_ > 20u) {
            enterFault(FeedbackTimeout, now);
            return action;
        }
        for (unsigned i = 0; i < kAxes; ++i) {
            if (motor_[i].t_mos >= 90u || motor_[i].t_rotor >= 90u) {
                enterFault(Temperature, now);
                return action;
            }
        }
        if (tx_ready && now >= next_mit_ms_) {
            const unsigned node = mit_node_;
            action.type = Mit;
            action.frame = mitFrame(node + 1, hold_target_[node], 0.0f, tuning_.kp[node],
                                    tuning_.kd[node], 0.0f);
            ++mits_;
            mit_node_ = (mit_node_ + 1) % kAxes;
            next_mit_ms_ = now + 1u;
        }
        // Communication Hold preserves the original arm_zero/q_zero mapping.
        // A small hand movement during the hold is allowed and is caught up at
        // max_rate; a large disagreement must be re-aligned before Follow.
        diag_.hand_mismatch = 0;
        if (diag_.references) {
            for (unsigned i = 0; i < kAxes; ++i) {
                const auto& p = kProfile[i];
                const float expected = arm_zero_[i] + p.sign * (last_q_[i] - q_zero_[i]);
                if (std::fabs(expected - hold_target_[i]) > kResumeDeviationRad)
                    diag_.hand_mismatch |= 1u << i;
            }
        }
        if (diag_.references && diag_.hand_mismatch) {
            source_quiet_since_ = now;
            return action;
        }
        if (!hold_locked_ && now - hold_start_ >= kHoldMs && source_ok_
            && allMotors(now, 1) && now - source_quiet_since_ >= kObserveQuietMs) {
            if (!diag_.references) {
                for (unsigned i = 0; i < kAxes; ++i) {
                    arm_zero_[i] = hold_target_[i];
                    q_zero_[i] = last_q_[i];
                }
                homed_ref_ = source_flags_ & 1u;
                ++diag_.references;
            } else {
                ++diag_.resumes;
            }
            for (unsigned i = 0; i < kAxes; ++i) {
                target_[i] = hold_target_[i];
                filtered_q_[i] = last_q_[i];
            }
            phase_ = Follow;
            last_target_ms_ = now;
        }
        return action;
    }

    void holdFromFollow(uint32_t now) {
        ++diag_.holds;
        diag_.last_hold_ms = now;
        diag_.last_reason = source_reason_;
        for (unsigned i = 0; i < kAxes; ++i) hold_target_[i] = target_[i];
        phase_ = Hold;
        hold_start_ = now;
        source_quiet_since_ = now;
        next_mit_ms_ = now;
    }

    Action followAction(uint32_t now, bool tx_ready) {
        Action action{};
        if (!source_ok_) { holdFromFollow(now); return action; }
        if (!allMotors(now, 1)) { enterFault(FeedbackTimeout, now); return action; }
        for (unsigned i = 0; i < kAxes; ++i) {
            if (motor_[i].t_mos >= 90u || motor_[i].t_rotor >= 90u) {
                enterFault(Temperature, now);
                return action;
            }
        }
        const uint32_t dt = now - last_target_ms_;
        if (dt > 20u) { enterFault(Timing, now); return action; }
        last_target_ms_ = now;
        for (unsigned i = 0; i < kAxes; ++i) {
            filtered_q_[i] += tuning_.filter * (last_q_[i] - filtered_q_[i]);
            const float wanted = arm_zero_[i] + static_cast<float>(kProfile[i].sign)
                                 * (filtered_q_[i] - q_zero_[i]);
            const float step = tuning_.max_rate * static_cast<float>(dt) / 1000.0f;
            if (!std::isfinite(wanted)) { enterFault(SourceState, now); return action; }
            float next = target_[i];
            if (wanted > next + step) next += step;
            else if (wanted < next - step) next -= step;
            else next = wanted;
            const float limit = kProfile[i].pmax;
            if (next > limit) next = limit;
            if (next < -limit) next = -limit;
            target_[i] = next;
        }
        if (tx_ready && now >= next_mit_ms_) {
            const unsigned node = mit_node_;
            action.type = Mit;
            action.frame = mitFrame(node + 1, target_[node], 0.0f, tuning_.kp[node],
                                    tuning_.kd[node], 0.0f);
            ++mits_;
            mit_node_ = (mit_node_ + 1) % kAxes;
            next_mit_ms_ = now + 1u;
        }
        return action;
    }

    Action homeAction(uint32_t now, bool tx_ready) {
        Action action{};
        const uint32_t dt = now - last_target_ms_;
        if (dt > 20u) { enterFaultDirect(Timing); return action; }
        last_target_ms_ = now;
        const float step = kHomeRateRadS * static_cast<float>(dt) / 1000.0f;
        bool arrived = true;
        for (unsigned i = 0; i < kAxes; ++i) {
            float next = target_[i];
            const float h = home_target_[i];
            if (next < h - step) next += step;
            else if (next > h + step) next -= step;
            else next = h;
            target_[i] = next;
            if (std::fabs(next - h) > 0.0005f) arrived = false;
        }
        if (tx_ready && now >= next_mit_ms_) {
            const unsigned node = mit_node_;
            action.type = Mit;
            action.frame = mitFrame(node + 1, target_[node], 0.0f, tuning_.kp[node],
                                    tuning_.kd[node], 0.0f);
            ++mits_;
            mit_node_ = (mit_node_ + 1) % kAxes;
            next_mit_ms_ = now + 1u;
        }
        if (arrived) {
            if (!home_settle_since_) home_settle_since_ = now;
            if (now - home_settle_since_ >= kHomeSettleMs) {
                if (home_to_fault_) {
                    phase_ = Fault;
                } else {
                    for (unsigned i = 0; i < kAxes; ++i) hold_target_[i] = home_target_[i];
                    phase_ = Hold;
                    hold_locked_ = true;
                    hold_start_ = now;
                    next_mit_ms_ = now;
                }
            }
        } else {
            home_settle_since_ = 0;
        }
        if (now - home_start_ > kHomeTimeoutMs) {
            if (home_to_fault_) {
                phase_ = Fault;
                reason_ = static_cast<uint32_t>(home_reason_);
            } else {
                // A HOME-to-hold that cannot finish must keep controlling the
                // arm. The safe-stop supervisor releases torque only after it
                // confirms actual feedback at the fixed pose. Never turn a
                // timeout into an unintended disable.
                for (unsigned i = 0; i < kAxes; ++i) hold_target_[i] = target_[i];
                phase_ = Hold;
                hold_locked_ = true;
                hold_start_ = now;
                next_mit_ms_ = now;
                reason_ = static_cast<uint32_t>(home_reason_);
            }
        }
        return action;
    }

    Action faultAction(uint32_t now, bool bus_ok, bool tx_ready) {
        Action action{};
        if (!bus_ok || !tx_ready || commanded_ == 0) return action;
        if (now < next_disable_ms_) return action;
        const unsigned node = disable_node_;
        if (commanded_ & (1u << node)) {
            action.type = DisableMotor;
            action.frame = commandFrame(node + 1, false);
            ++disables_;
        }
        disable_node_ = (disable_node_ + 1) % kAxes;
        next_disable_ms_ = now + 1u;
        return action;
    }

    uint32_t seenMask(uint32_t now) const {
        uint32_t mask = 0;
        for (unsigned i = 0; i < kAxes; ++i)
            if (motorFresh(motor_[i], now)) mask |= 1u << i;
        return mask;
    }

    void fillReport(uint32_t now, const Source& source) {
        Report& r = report_;
        r.now = now;
        r.phase = static_cast<uint32_t>(phase_);
        r.reason = reason_;
        r.source_ms = source.source_ms;
        r.source_age = source_seen_ ? now - last_source_ms_ : 0xffffffffu;
        r.source_flags = source.flags;
        r.source_online = source.online;
        r.source_valid = source_ok_ ? 1u : 0u;
        r.enabled = enabled_;
        r.seen = seenMask(now);
        r.commanded = commanded_;
        r.enable_index = enable_node_;
        r.enable_wait = enable_wait_ ? 1u : 0u;
        r.queries = queries_;
        r.enables = enables_;
        r.mits = mits_;
        r.disables = disables_;
        r.tx_fail = tx_fail_;
        r.rx_frames = rx_frames_;
        r.motor_error_mask = 0;
        for (unsigned i = 0; i < kAxes; ++i) {
            r.q_src[i] = source.q[i];
            r.q_src_zero[i] = q_zero_[i];
            r.q_target[i] = phase_ == Hold ? hold_target_[i] : target_[i];
            r.q_pos[i] = decodePosition(motor_[i].pos, kProfile[i]);
            diag_.tracking_error[i] = r.q_target[i] - r.q_pos[i];
            diag_.torque_raw[i] = motor_[i].torque;
            diag_.velocity_raw[i] = motor_[i].vel;
            r.kp[i] = tuning_.kp[i];
            r.kd[i] = tuning_.kd[i];
            r.motor_state[i] = motor_[i].state;
            r.motor_age[i] = motor_[i].seen ? now - motor_[i].seen_ms : 0xffffffffu;
            r.motor_temp[i] = motor_[i].t_rotor;
            r.motor_error_code[i] = motor_[i].error ? motor_[i].error_code
                                                    : (motor_[i].state > 1 ? motor_[i].state : 0);
            if (motor_[i].error || motor_[i].state > 1) r.motor_error_mask |= 1u << i;
            diag_.home_target[i] = home_target_[i];
        }
        diag_.home_ready = home_ready_ ? 1u : 0u;
        diag_.home_to_fault = home_to_fault_ ? 1u : 0u;
        diag_.home_reason = static_cast<uint32_t>(home_reason_);
        diag_.source_keys = source.keys;
    }

    Phase phase_ = Observe;
    uint32_t reason_ = 0;
    uint32_t last_step_ = 0;
    uint32_t next_query_ = 0, query_node_ = 0;
    uint32_t last_source_ms_ = 0, last_serial_ = 0, source_quiet_since_ = 0;
    uint32_t next_mit_ms_ = 0, next_disable_ms_ = 0, disable_node_ = 0;
    uint32_t drive_error_since_ = 0, last_clear_ms_ = 0, clear_node_ = 0;
    uint32_t enable_next_ms_ = 0, enable_try_ms_ = 0, enable_start_ = 0;
    uint32_t enable_attempts_ = 0, enable_node_ = 0;
    uint32_t hold_start_ = 0, last_target_ms_ = 0, mit_node_ = 0;
    uint32_t enable_mit_node_ = 0, next_enable_mit_ms_ = 0;
    uint32_t boot_until_ = 0;
    uint32_t enabled_ = 0, commanded_ = 0;
    uint32_t queries_ = 0, enables_ = 0, mits_ = 0, disables_ = 0, tx_fail_ = 0, rx_frames_ = 0;
    uint32_t homed_ref_ = 0;
    uint8_t source_flags_ = 0;
    float last_q_[kAxes]{}, q_zero_[kAxes]{}, arm_zero_[kAxes]{}, target_[kAxes]{},
          hold_target_[kAxes]{}, filtered_q_[kAxes]{};
    Tuning tuning_ = kDefaultTuning;
    bool source_seen_ = false, source_fresh_ = false, source_ok_ = false, source_state_ok_ = false;
    bool enable_wait_ = false;
    bool fixed_start_ = false;
    Motor motor_[kAxes]{};
    bool have_serial_ = false, have_sample_ = false;
    Reason source_reason_ = Ok;
    bool home_ready_ = false, home_to_fault_ = false, hold_locked_ = false;
    uint8_t last_keys_ = 0;
    Reason home_reason_ = Ok;
    uint32_t home_start_ = 0, home_settle_since_ = 0;
    float home_target_[kAxes]{};
    LinkDiagnostics diag_{};
    Report report_{};
    bool fixed_start_required_ = true;
    uint32_t query_period_ms_ = 0;
};
} // namespace arm_follow
