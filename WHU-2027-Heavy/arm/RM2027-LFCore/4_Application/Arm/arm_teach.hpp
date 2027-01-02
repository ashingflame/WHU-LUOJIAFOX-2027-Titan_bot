#pragma once
#include "teach_store.hpp"

namespace teach {
enum Phase : uint32_t {
    Idle, Releasing, Free, Armed, Recording, Ready, Enabling, Align, Playing, Hold, Fault, Storage
};
enum Reason : uint32_t {
    Ok, BadRequest, Moving, OffStart, Short, Bus, Tx, Timeout, Drive, Hot,
    Timing, BadPath, Tracking, Disabled, StoreFailed, EnableFailed, AlignTimeout
};
enum Request : uint32_t {
    Release = 0x46524545, Record = 0x52454331, Finish = 0x454e4421,
    Save = 0x53415645, Load = 0x4c4f4144, Play = 0x504c4159,
    ApproachPlay = 0x41504c59, Stop = arm_follow::kStopKey, Disable = arm_follow::kDisableKey,
    Shift = 0x53484654, Original = 0x4f524947
};
constexpr float kDegToRad = 0.017453292519943295f;
constexpr float kShiftRad[kAxes] = {0,0,1.92f*kDegToRad,0,5.19f*kDegToRad,0};
constexpr uint32_t kAll = (1u << kAxes) - 1;
constexpr float kStartTolerance = 0.03f;
// Entry envelope only. In the unified image, powered position error is not a
// disable condition; only drive/feedback/bus/timing/temperature faults latch.
constexpr float kApproachLimit = 20.0f * kDegToRad;
constexpr float kApproachPeakRadS = 0.05625f;
constexpr uint32_t kApproachMs = 5000, kSettleMs = 300;
constexpr float kTrigger = 0.025f;
constexpr uint32_t kHistory = 50; // retain one second before motion

inline uint32_t approachDurationMs(float distance) {
    // max d(10u^3 - 15u^4 + 6u^5)/du = 1.875 at u = 0.5.
    const float ms = 1875.0f * std::fabs(distance) / kApproachPeakRadS;
    return ms <= kApproachMs ? kApproachMs : static_cast<uint32_t>(std::ceil(ms));
}

struct Report {
    uint32_t now, phase, reason, axis, last_request, requests, fresh, enabled, quiet;
    uint32_t count, duration_ms, replay_ms, generation, queries, mits, disables, enables;
    float stretch;
    uint32_t age[kAxes], raw[kAxes], state[kAxes], temp[kAxes];
    float position[kAxes], target[kAxes], start_delta[kAxes];
    uint32_t align_ms, settled_ms;
    uint32_t shifted;
    float trip_error_rad;
};

class Controller {
    using Action = arm_follow::Action;
    uint32_t last_ = 0, since_ = 0, sent_ = 0, index_ = 0, epoch_ = 0, next_ = 0;
    uint32_t load_generation_ = 0;
    uint32_t seen_ = 0, rx_ms_[kAxes]{}, quiet_since_[kAxes]{};
    float anchor_[kAxes]{}, align_from_[kAxes]{}, initial_[kAxes]{};
    Path& path_;

    void enter(Phase phase) {
        r.phase = phase;
        since_ = r.now;
        index_ = sent_ = 0;
    }
    void reject(Reason why, unsigned axis = 0) {
        r.reason = why;
        r.axis = axis;
    }
    bool powered() const { return r.phase >= Enabling && r.phase <= Hold; }

    float offset(unsigned i) const { return r.shifted ? kShiftRad[i] : 0.0f; }
    float start(unsigned i) const { return path_.rows[0].axis[i].angle(i) + offset(i); }

    // Only select a playback transformation while disabled. Never edit the
    // recorded samples, which are also the input to the storage CRC.
    void selectShift(bool apply) {
        if (apply) {
            for (unsigned i=0; i<kAxes; ++i) {
                if (!kShiftRad[i]) continue;
                const auto& profile = arm_follow::kProfile[i];
                const float lo = arm_follow::decodePosition(256,profile);
                const float hi = arm_follow::decodePosition(65279,profile);
                for (unsigned j=0; j<path_.count; ++j) {
                    const float q = path_.rows[j].axis[i].angle(i) + kShiftRad[i];
                    if (q < lo || q > hi) { reject(BadPath,i+1); return; }
                }
            }
        }
        r.shifted = apply;
        for (unsigned i=0; i<kAxes; ++i) r.start_delta[i] = r.position[i]-start(i);
    }

    void observe(uint32_t now) {
        r.now = now;
        r.fresh = r.quiet = r.enabled = 0;
        for (unsigned i=0; i<kAxes; ++i) {
            const unsigned bit = 1u << i;
            r.age[i] = (seen_ & bit) ? now-rx_ms_[i] : ~0u;
            if (r.age[i] <= 20) {
                r.fresh |= bit;
                if (r.state[i] == 1) r.enabled |= bit;
                if (now-quiet_since_[i] >= 300 && r.temp[i] < 60) r.quiet |= bit;
            }
            if (path_.count) r.start_delta[i] = r.position[i]-start(i);
        }
        r.count = path_.count;
        r.duration_ms = path_.duration;
        r.stretch = path_.stretch;
    }

    bool withinApproach() {
        for (unsigned i=0; i<kAxes; ++i)
            if (std::fabs(r.start_delta[i]) > kApproachLimit) {
                reject(OffStart,i+1);
                return false;
            }
        return true;
    }

    void beginAlignment() {
        // Re-sample after all six enable replies. An already powered Hold
        // retains its command to avoid dropping the existing holding torque.
        float distance = 0;
        for (unsigned i=0; i<kAxes; ++i) {
            if (r.phase == Enabling) r.target[i] = r.position[i];
            align_from_[i] = r.target[i];
            const float travel = std::fabs(start(i)-align_from_[i]);
            const float measured = std::fabs(r.start_delta[i]);
            if (travel > distance) distance = travel;
            if (measured > distance) distance = measured;
        }
        r.align_ms = approachDurationMs(distance);
        enter(Align);
    }

    void beginPlayback() {
        const bool holding = r.phase == Hold;
        if ((!holding && r.phase != Ready) || path_.count < kMinRows) {
            reject(BadRequest);
            return;
        }
        if (r.fresh != kAll || r.enabled != (holding ? kAll : 0u)) {
            reject(Drive);
            return;
        }
        if (r.quiet != kAll) { reject(Moving); return; }
        if (!withinApproach()) return;
        // Keep a loaded arm under continuous control between runs. The
        // previous command must also be inside the planned approach envelope.
        if (holding) {
            for (unsigned i=0; i<kAxes; ++i) {
                if (std::fabs(r.target[i]-start(i)) > kApproachLimit ||
                    std::fabs(r.target[i]-r.position[i]) > kStartTolerance) {
                    reject(OffStart,i+1);
                    return;
                }
            }
        }
        r.align_ms = r.settled_ms = r.replay_ms = 0;
        // A new request is required for each run. Never cycle drive power
        // when all six enable acknowledgements are already present.
        if (holding) beginAlignment();
        else {
            for (unsigned i=0; i<kAxes; ++i) r.target[i] = r.position[i];
            enter(Enabling);
        }
    }

    void command(uint32_t cmd) {
        if (!cmd) return;
        r.last_request = cmd;
        ++r.requests;
        if (r.phase == Fault) return;
        reject(Ok);
        if (cmd == Disable) { fail(Disabled); return; }
        if (cmd == Release && (r.phase == Idle || r.phase == Hold)) {
            seen_ = 0;
            enter(Releasing);
        } else if (cmd == Stop && powered()) {
            if (r.phase == Enabling) fail(Disabled);
            else enter(Hold); // freeze the last commanded pose, never go home
        } else if ((cmd == Finish || cmd == Stop) && (r.phase == Recording || r.phase == Armed)) {
            if (r.phase == Armed || path_.count < kMinRows) {
                path_.clear();
                reject(Short);
                enter(Free);
            } else enter(Ready);
        } else if ((cmd == Shift || cmd == Original) && r.phase == Ready) {
            selectShift(cmd == Shift);
        } else if (cmd == Record && (r.phase == Free || r.phase == Ready)) {
            if (r.quiet != kAll) { reject(Moving); return; }
            path_.clear();
            for (unsigned i=0; i<kAxes; ++i) initial_[i] = r.position[i];
            r.shifted = r.generation = r.replay_ms = 0;
            epoch_ = r.now - 10;
            next_ = 0;
            enter(Armed);
        } else if (cmd == Play || cmd == ApproachPlay) {
            beginPlayback();
        } else if ((cmd == Save && r.phase == Ready) || (cmd == Load && r.phase == Free)) {
            if (r.quiet != kAll) { reject(Moving); return; }
            if (cmd == Load) r.shifted = 0;
            enter(Storage);
        } else reject(BadRequest);
    }

    void capture() {
        uint32_t t = r.now - epoch_;
        if (t < next_) return;
        // Slide a short history while waiting. Keep the trigger reference
        // fixed so even slow movements accumulate against the original pose.
        if (r.phase == Armed && path_.count) {
            for (unsigned i=0; i<kAxes; ++i)
                if (std::fabs(r.position[i]-initial_[i]) >= kTrigger) {
                    enter(Recording);
                    break;
                }
            if (r.phase == Armed && path_.count == kHistory) {
                path_.clear();
                for (unsigned j=1; j<kHistory; ++j) {
                    Row old = path_.rows[j];
                    for (auto& s : old.axis) s.ms -= kPeriod;
                    if (!path_.append(old)) { fail(BadPath); return; }
                }
                epoch_ += kPeriod;
                t -= kPeriod;
            }
        }
        Row row{};
        for (unsigned i=0; i<kAxes; ++i) {
            if (r.age[i] > 10 || t-r.age[i] > 60020) { fail(Timeout,i+1); return; }
            row.axis[i] = {uint16_t(t-r.age[i]), uint16_t(r.raw[i])};
        }
        if (!path_.append(row)) { fail(BadPath); return; }
        next_ = path_.count*kPeriod + 10;
        if (path_.count == kCapacity) enter(Ready);
    }

    Action cycle() {
        const unsigned i = index_;
        index_ = (index_+1) % kAxes;
        const uint32_t bit = 1u << i;
        if (r.phase == Fault || (r.phase == Releasing && !(sent_ & bit))) {
            sent_ |= bit;
            ++r.disables;
            return {arm_follow::DisableMotor, arm_follow::commandFrame(i+1,false)};
        }
        if (r.phase == Enabling && !(sent_ & bit)) {
            sent_ |= bit;
            ++r.enables;
            return {arm_follow::EnableMotor, arm_follow::commandFrame(i+1,true)};
        }
        if (!powered() || !(r.enabled & bit)) {
            ++r.queries;
            return {arm_follow::Query, arm_follow::queryFrame(i+1)};
        }
        const uint32_t dt = r.now - since_;
        if (r.phase == Align) {
            // All axes share a time base with zero end velocity and acceleration.
            const float u = dt < r.align_ms ? float(dt)/r.align_ms : 1.0f;
            const float blend = u*u*u*(10.0f+u*(-15.0f+6.0f*u));
            r.target[i] = align_from_[i] + blend *
                (start(i)-align_from_[i]);
        } else if (r.phase == Playing) {
            const float t = dt / path_.stretch - 20;
            r.target[i] = path_.target(i,t) + offset(i);
            r.replay_ms = t > 0 ? uint32_t(t) : 0;
            if (t >= path_.duration + 20) {
                sent_ |= bit;
                if (sent_ == kAll) {
                    r.replay_ms = path_.duration;
                    enter(Hold);
                }
            }
        }
        ++r.mits;
        const auto& gains = arm_follow::kDefaultTuning;
        return {arm_follow::Mit, arm_follow::mitFrame(i+1,r.target[i],0,gains.kp[i],gains.kd[i],0)};
    }

public:
    Report r{};
    explicit Controller(Path& path) : path_(path) { path_.clear(); }

    // Zero loads the latest stored generation; nonzero requests that exact
    // generation (the unified Z key locks the first take this way).
    void setLoadGeneration(uint32_t generation) { load_generation_ = generation; }

    void fail(Reason why, unsigned axis = 0) {
        if (r.phase == Fault) return;
        reject(why,axis);
        enter(Fault);
    }

    // Operator-requested retry after a latched Teach fault. The application
    // must first verify that every drive is off, feedback is fresh, bus/timing
    // are healthy and temperatures are safe. This only returns the controller
    // to Idle; it never enables torque and preserves the stored path.
    void clearFault() {
        if (r.phase != Fault) return;
        r.reason = Ok;
        r.axis = 0;
        r.trip_error_rad = 0;
        seen_ = r.quiet = r.fresh = 0;
        for (unsigned i = 0; i < kAxes; ++i) {
            rx_ms_[i] = 0;
            quiet_since_[i] = 0;
        }
        enter(Idle);
    }

    // Only classic standard data frames from the dedicated arm bus reach here.
    void rx(uint32_t now, uint32_t id, uint32_t dlc, const uint8_t* d) {
        if (dlc != 8 || !d) return;
        const unsigned node = d[0] & 15u;
        if (!node || node > kAxes || id != (node == 4 ? 0x12u : 0u)) return;
        const unsigned i = node-1, bit = 1u << i;
        r.raw[i] = (uint32_t(d[1])<<8) | d[2];
        r.state[i] = d[0]>>4;
        r.temp[i] = d[6] > d[7] ? d[6] : d[7];
        r.position[i] = arm_follow::decodePosition(r.raw[i],arm_follow::kProfile[i]);
        const unsigned v = (unsigned(d[3])<<4) | (d[4]>>4);
        if (!(seen_ & bit) || now-rx_ms_[i] > 20 || v < 2040 || v > 2056 ||
            std::fabs(anchor_[i]-r.position[i]) > 0.005f) {
            anchor_[i] = r.position[i];
            quiet_since_[i] = now;
        }
        seen_ |= bit;
        rx_ms_[i] = now;
        if (r.phase == Idle || r.phase == Fault) return;
        if (r.temp[i] >= 80) fail(Hot,node);
        else if (r.state[i] > 1 || r.raw[i] < 256 || r.raw[i] > 65279) fail(Drive,node);
        else if (r.phase == Releasing) {
            if (!(sent_ & bit)) seen_ &= ~bit;
        } else if (r.phase == Enabling) {
            if (r.state[i] && !(sent_ & bit)) fail(Drive,node);
        } else if (r.state[i] != unsigned(powered())) fail(Drive,node);
    }

    Action step(uint32_t now, uint32_t cmd, bool bus_ok, bool tx_ready) {
        const uint32_t gap = now-last_;
        observe(now);
        if (r.phase != Idle && r.phase != Fault) {
            if (!bus_ok) fail(Bus);
            else if (gap > 10) fail(Timing);
            else if (r.phase != Releasing && r.fresh != kAll) fail(Timeout);
        }
        command(cmd);
        if (r.phase == Idle || r.phase == Storage) return {};
        if (!bus_ok) fail(Bus);
        if (!tx_ready) { fail(Tx); return {}; }
        if (gap == 0) return {};
        last_ = now;
        const uint32_t dt = now-since_;
        if (r.phase == Releasing) {
            if (dt > 150) fail(Timeout);
            else if (sent_ == kAll && r.fresh == kAll && !r.enabled)
                enter(path_.count >= kMinRows ? Ready : Free);
        } else if (r.phase == Armed || r.phase == Recording) capture();
        else if (r.phase == Enabling) {
            if (dt > 18 || !withinApproach())
                fail(EnableFailed);
            else if (sent_ == kAll && r.enabled == kAll) beginAlignment();
        } else if (r.phase == Align && dt >= r.align_ms) {
            // Do not advance the path clock just because the command arrived.
            // Wait for all actual positions to settle at the recorded start.
            // Do not require the global quiet bit here: it includes the motor
            // velocity report, which can keep ID4's small loaded jitter above
            // the threshold and cause a false AlignTimeout even though all six
            // positions are already inside the 0.03 rad start band.
            bool in_band = r.enabled == kAll;
            for (float delta : r.start_delta)
                if (std::fabs(delta) > kStartTolerance) in_band = false;
            r.settled_ms = in_band ? r.settled_ms + gap : 0;
            if (r.settled_ms >= kSettleMs) enter(Playing);
            else if (dt >= r.align_ms + 5000) {
                reject(AlignTimeout);
                enter(Hold);
            }
        }
        return cycle();
    }

    template<class Device> void storage(Device& device) {
        if (r.phase != Storage) return;
        Store<Device> store(device);
        const auto gen = r.last_request == Save ? store.save(path_)
            : (load_generation_ ? store.loadGeneration(path_, load_generation_)
                                : store.load(path_));
        load_generation_ = 0;
        if (gen) r.generation = gen;
        else reject(StoreFailed);
    }

    void resume(uint32_t now) {
        // Flash erase may block the single bank. Requalify every axis.
        last_ = r.now = now;
        seen_ = r.quiet = r.fresh = 0;
        enter(Releasing);
        sent_ = kAll; // already disabled; only send queries
    }
};
} // namespace teach
