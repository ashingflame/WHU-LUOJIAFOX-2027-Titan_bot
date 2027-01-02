#pragma once
#include "arm_observation.hpp"
#include "dm_query.hpp"
#include <cmath>

// Observer only. No target generation, persistent writes or motion interface.
namespace cal {
enum Phase : uint32_t { Idle, Collecting, Reference, Invalid, Compared };
enum Reason : uint32_t { Ok, Source, Interrupted, Unstable, Reply, Incomplete, Order };
struct Report {
    uint32_t request, phase, reason, samples, epoch, compared_axis;
    float hand[6], vehicle[6], hand_delta[6], vehicle_delta[6];
};
static_assert(sizeof(Report)==120, "SWD report");
struct Capture {
    uint32_t clock=0, frame=0, start=0, errors=0, flags=0, axis=0;
    float sum[6]{}, lo[6]{}, hi[6]{};
    uint32_t n[6]{}, low[6]{}, high[6]{}, total[6]{};
    void fail(volatile Report& r, Reason why) {
        r.phase=Invalid;
        r.reason=why;
    }
    // Return true only for a newly requested bounded status survey.
    bool step(volatile Report& r, const volatile arm::View& v,
              const volatile dm_query::Survey& d, bool compact) {
        const uint32_t cmd=r.request;
        if (cmd) r.request=0;
        const bool busy=r.phase==Collecting;
        const bool valid=r.phase==Reference || r.phase==Compared;
        if (!busy && !valid && !cmd) return false;
        const uint32_t err=v.rejected+v.stale+v.uart_errors+v.poll_gaps+v.can.lost;
        if (!compact || !v.transport_fresh || v.online!=63 || v.flags>1) {
            fail(r,Source); return false;
        }
        if (busy || valid) {
            const uint32_t delta=(v.source_ms-clock)&65535;
            if (err!=errors || flags!=v.flags || delta>=160 ||
                (frame!=v.frames_0302 && !delta)) {
                fail(r,Interrupted); return false;
            }
        }
        for(unsigned j=0;j<6;++j) if(!std::isfinite(v.q_by_id[j])) {
            fail(r,Source); return false;
        }
        const bool changed=frame!=v.frames_0302;
        frame=v.frames_0302;
        clock=v.source_ms;
        if (cmd && !busy) {
            // 1 = reference, 11..16 = one comparison against that reference.
            if (cmd!=1 && (!valid || cmd<11 || cmd>16)) {
                fail(r,Order); return false;
            }
            axis=cmd==1?0:cmd-10;
            r.phase=Collecting; r.samples=1; r.reason=Ok; r.compared_axis=0;
            start=v.now_ms; errors=err; flags=v.flags;
            for(unsigned j=0;j<6;++j) {
                lo[j]=hi[j]=sum[j]=v.q_by_id[j];
                total[j]=n[j]=high[j]=0; low[j]=65535;
                r.vehicle_delta[j]=r.hand_delta[j]=0;
            }
            return true;
        }
        if (valid) {
            for(unsigned j=0;j<6;++j) if (r.phase==Reference) r.hand_delta[j]=v.q_by_id[j]-r.hand[j];
            return false;
        }
        if (v.now_ms-start>2200 || d.tx_failed || d.unmatched || d.done>1) {
            fail(r,Incomplete); return false;
        }
        if (changed) ++r.samples;
        for(unsigned j=0;j<6;++j) {
            const float h=v.q_by_id[j];
            if(changed) {
                sum[j]+=h;
                if (h<lo[j]) lo[j]=h;
                if (h>hi[j]) hi[j]=h;
            }
            if (hi[j]-lo[j]>0.00436f) {fail(r,Unstable);return false;}
            const auto& a=d.axis[j];
            if (a.count==n[j]) continue;
            if (a.count!=n[j]+1 || a.count>3 || a.status ||
                a.feedback_id!=(j==3?0x12u:0u) || a.pos_raw>65535) {
                fail(r,Reply);return false;
            }
            ++n[j]; total[j]+=a.pos_raw;
            if(a.pos_raw<low[j]) low[j]=a.pos_raw;
            if(a.pos_raw>high[j]) high[j]=a.pos_raw;
            if(high[j]-low[j]>10) {fail(r,Unstable);return false;}
        }
        if (!d.done) return false;
        if(d.mask!=63 || d.attempts!=18 || d.queued!=18 || d.tx_ok!=18 || r.samples<25) {
            fail(r,Incomplete);return false;
        }
        for(auto count:n) if(count!=3) {fail(r,Incomplete);return false;}
        for(unsigned j=0;j<6;++j) {
            const float hand=sum[j]/r.samples;
            const float vehicle=(j<3?12.5f:12.566f)*(2.f*total[j]/(3.f*65535.f)-1.f);
            if (!axis) {r.hand[j]=hand;r.vehicle[j]=vehicle;}
            r.hand_delta[j]=hand-r.hand[j];
            r.vehicle_delta[j]=vehicle-r.vehicle[j];
        }
        r.compared_axis=axis;
        ++r.epoch;
        r.phase=axis?Compared:Reference;
        return false;
    }
};
}
