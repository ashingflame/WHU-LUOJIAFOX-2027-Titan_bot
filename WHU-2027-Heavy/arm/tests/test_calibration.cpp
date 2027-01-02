#include "arm_calibration.hpp"
#include <cassert>
#include <cstdio>
struct Fixture {
    cal::Capture c{};
    cal::Report r{};
    arm::View v{};
    dm_query::Survey d{};
    Fixture() { v.transport_fresh=1;v.online=63;v.frames_0302=4;v.source_ms=65000; }
    bool step(){return c.step(r,v,d,true);}
    void start(unsigned cmd=1){r.request=cmd;assert(step());d={};assert(r.phase==cal::Collecting);}
    void finish(int delta=0){
        for(int i=0;i<36;++i) {
            v.now_ms+=40;
            v.source_ms=(v.source_ms+40)&65535;
            ++v.frames_0302;
            if(i%2==0) {
                unsigned j=(i/2)%6;
                auto& a=d.axis[j]; a.feedback_id=j==3?18:0; ++a.count;
                a.pos_raw=32768+(j==1?delta:0);d.mask|=1u<<j;
                ++d.attempts;++d.queued;++d.tx_ok;
            }
            assert(!step());
        }
        d.done=1;assert(!step());
    }
};
int main(){
    Fixture f;assert(!f.step()&&f.r.phase==cal::Idle);
    f.start();f.finish();assert(f.r.phase==cal::Reference&&f.r.epoch==1);
    f.v.q_by_id[1]=.03f;f.start(12);f.finish(-100);
    assert(f.r.phase==cal::Compared&&f.r.compared_axis==2&&f.r.hand_delta[1]>.029f&&f.r.vehicle_delta[1]<0);
    f.v.transport_fresh=0;f.step();assert(f.r.phase==cal::Invalid);
    f.v.transport_fresh=1;assert(!f.step()&&f.r.phase==cal::Invalid);
    for(unsigned fault=0;fault<11;++fault) {
        Fixture x;x.start();
        switch(fault) {
        case 0:x.v.online=61;break;
        case 1:x.v.uart_errors++;break;
        case 2:x.v.flags=1;break;
        case 3:x.v.stale++;break;
        case 4:x.v.q_by_id[2]=.1f;x.v.frames_0302++;x.v.source_ms+=40;break;
        case 5:x.d.done=1;break;
        case 6:x.d.tx_failed=1;break;
        case 7:x.d.axis[0].count=1;x.d.axis[0].status=1;break;
        case 8:x.d.axis[3].count=1;break;
        case 9:x.v.q_by_id[0]=NAN;break;
        case 10:x.v.source_ms+=160;break;
        }
        assert(!x.step()&&x.r.phase==cal::Invalid&&!x.r.epoch);
    }
    Fixture y;y.start();y.d.axis[0].count=1;y.step();
    y.d.axis[0].pos_raw=11;y.d.axis[0].count=2;y.step();assert(y.r.reason==cal::Unstable);
    Fixture k;k.r.request=11;assert(!k.step()&&k.r.reason==cal::Order);
    puts("PASS reference, comparison, wrap, loss, invalid frames, movement, CAN status and no auto-retry");
}
