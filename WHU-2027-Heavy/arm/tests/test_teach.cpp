#include "arm_teach.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using namespace teach;

struct Memory {
    uint8_t bytes[2][kSectorBytes];
    bool interrupt = false;
    Memory() { std::memset(bytes,0xff,sizeof(bytes)); }
    bool available() { return true; }
    const uint8_t* data(unsigned i) { return bytes[i]; }
    bool begin() { return true; }
    bool end() { return true; }
    bool erase(unsigned i) { std::memset(bytes[i],0xff,kSectorBytes); return true; }
    bool write(unsigned i,unsigned off,const void* src,unsigned n) {
        if (interrupt && off == 32) return false;
        assert(i<2 && off+n <= kSectorBytes);
        std::memcpy(bytes[i]+off,src,n);
        return true;
    }
};

struct Bench {
    Path path{};
    Controller c{path};
    Report& r = c.r;
    uint32_t now = 0xfffffdddu;
    uint16_t raw[6] = {25694,48162,34288,37967,23865,38948};
    // Feedback velocity field (12-bit, 2048 = zero). Tests may raise this to
    // model a loaded motor's small jitter while keeping its position fixed.
    uint16_t velocity = 2047;
    bool on[6]{}, block = false;
    unsigned drop = 0;
    arm_follow::Action last{};
    void tick(uint32_t cmd=0, bool bus=true, bool tx=true) {
        ++now;
        if (last.type != arm_follow::NoAction) {
            auto& f = last.frame;
            unsigned node = last.type == arm_follow::Query ? f.data[0] : f.id;
            assert(node && node <= 6);
            unsigned i = node-1;
            if (last.type == arm_follow::EnableMotor && !block) on[i]=true;
            if (last.type == arm_follow::DisableMotor) on[i]=false;
            if (last.type == arm_follow::Mit) {
                assert(on[i]);
                raw[i] = uint16_t((f.data[0]<<8)|f.data[1]);
            }
            uint8_t d[8] = {uint8_t(node + (on[i] ? 16 : 0)),uint8_t(raw[i]>>8),
                            uint8_t(raw[i]),uint8_t(velocity>>4),
                            uint8_t(((velocity & 0x0fU)<<4) | 0x07U),0xff,25,24};
            if (node != drop) c.rx(now,node==4?0x12:0,8,d);
        }
        last = c.step(now,cmd,bus,tx);
    }
    void run(unsigned ms) { while (ms--) tick(); }
    void start() {
        tick(Play);
        assert(r.phase==Idle && !last.type);
        tick(Release);
        run(350);
        assert(r.phase==Free && r.enabled==0 && r.quiet==kAll && r.disables==6);
    }
    void teachPath() {
        start();
        tick(Record);
        run(1100);
        assert(r.phase==Armed && path.count==kHistory);
        for (unsigned n=0;n<800;++n) {
            ++raw[0]; --raw[3];
            tick();
        }
        run(100);
        tick(Finish);
        assert(r.phase==Ready && !r.enables && !r.mits);
        assert(path.count>80 && path.duration<1950 && path.stretch>=1.0f);
        assert(path.rows[1].axis[0].ms!=path.rows[1].axis[3].ms);
        assert(path.rows[0].axis[0].raw==25694);
    }
    void origin() {
        for (unsigned i=0; i<6; ++i) raw[i]=path.rows[0].axis[i].raw;
        run(350);
    }
};

void recordAndReplay() {
    Bench b;
    auto& r=b.r;
    b.teachPath();
    b.raw[0]=b.path.rows[0].axis[0].raw+1000; // beyond the 20 degree approach envelope
    b.run(350);
    b.tick(Play);
    assert(r.reason==OffStart && !r.enables);
    b.origin();
    b.tick(Play);
    b.run(kApproachMs+700);
    assert(r.phase==Playing && r.enabled==63 && r.enables==6);
    b.tick(Save);
    assert(r.reason==BadRequest && r.phase==Playing);
    float q=r.target[0];
    for (unsigned i=0; i<10000 && r.phase!=Hold; ++i) {
        b.tick();
        assert(std::fabs(q-r.target[0])<=0.00301f);
        q=r.target[0];
    }
    assert(r.phase==Hold && r.replay_ms==r.duration_ms);
    for (unsigned i=0; i<6; ++i)
        assert(std::fabs(r.target[i]-b.path.rows[b.path.count-1].axis[i].angle(i))<1e-5f);
    b.tick(Release);
    b.run(40);
    assert(r.phase==Ready && !r.enabled);
    b.origin();
    b.tick(Play);
    b.run(kApproachMs+750);
    b.tick(Stop);
    assert(r.phase==Hold);
    q=r.target[0];
    b.run(200);
    assert(r.target[0]==q);
    b.tick(Disable);
    b.run(10);
    assert(r.phase==Fault && r.enabled==0 && r.reason==Disabled);
}

void persistence() {
    static Memory m;
    Bench b;
    b.teachPath();
    b.run(350);
    b.tick(Save);
    assert(b.r.phase==Storage && !b.last.type);
    b.c.storage(m);
    assert(b.r.generation==1);
    b.c.resume(b.now+=400);
    b.run(350);
    assert(b.r.phase==Ready && !b.r.enabled);
    Bench reboot;
    reboot.start();
    reboot.tick(Load);
    reboot.c.storage(m);
    reboot.c.resume(reboot.now+=30);
    reboot.run(350);
    assert(reboot.r.phase==Ready && reboot.r.generation==1 && !reboot.r.enables);
    assert(reboot.path.count==b.path.count && reboot.path.stretch==b.path.stretch);
    assert(!std::memcmp(reboot.path.rows,b.path.rows,b.path.count*sizeof(Row)));
    Store<Memory> store(m);
    m.interrupt=true;
    assert(!store.save(b.path) && store.load(reboot.path)==1);
    m.interrupt=false;
    assert(store.save(b.path)==2);
    assert(store.load(reboot.path)==2);
    Bench previous;
    previous.start();
    previous.c.setLoadGeneration(1);
    previous.tick(Load);
    previous.c.storage(m);
    previous.c.resume(previous.now+=30);
    previous.run(350);
    assert(previous.r.phase==Ready && previous.r.generation==1);
    assert(previous.path.count==b.path.count);
    assert(!std::memcmp(previous.path.rows,b.path.rows,b.path.count*sizeof(Row)));
    static Path older;
    assert(store.loadGeneration(older,1)==1);
    assert(older.count==b.path.count);
    assert(!std::memcmp(older.rows,b.path.rows,b.path.count*sizeof(Row)));
    assert(store.loadGeneration(older,2)==2);
    assert(store.loadGeneration(older,3)==0);
    m.bytes[1][100]^=1;
    assert(store.load(reboot.path)==1);
    m.bytes[0][7]^=1;
    assert(!store.load(reboot.path));
    static Memory foreign;
    foreign.bytes[0][100]=foreign.bytes[1][200]=0;
    Store<Memory> keep(foreign);
    assert(!keep.save(b.path) && foreign.bytes[0][100]==0);
}

void faults() {
    Bench b;
    b.start();
    b.tick(Record);
    b.run(100);
    b.tick(Finish);
    assert(b.r.reason==Short && b.r.phase==Free);
    b.tick(Record);
    b.drop=4;
    b.run(50);
    assert(b.r.phase==Fault && b.r.reason==Timeout);
    b.tick(Play);
    assert(!b.r.enables && !b.r.mits);
    Bench e;
    e.teachPath();
    e.origin();
    e.block=true;
    e.tick(Play);
    e.run(30);
    assert(e.r.reason==EnableFailed && !e.r.mits);
    Bench j;
    j.start();
    j.tick(Record);
    j.raw[1]=1000;
    j.run(30);
    assert(j.r.reason==BadPath);
    Bench h;
    h.start();
    uint8_t d[8]={0x12,uint8_t(h.raw[1]>>8),uint8_t(h.raw[1]),0x7f,0xf7,0xff,85,24};
    h.c.rx(h.now,0,8,d);
    assert(h.r.reason==Hot);
    Bench a;
    a.start();
    a.tick(0,false);
    assert(a.r.reason==Bus);
    Bench f;
    f.start();
    f.tick(0,true,false);
    assert(f.r.reason==Tx);
    Bench g;
    g.start();
    g.now+=11;
    g.tick();
    assert(g.r.reason==Timing);
}

void fullBuffer() {
    Bench b;
    b.start();
    b.tick(Record);
    b.raw[4]+=75;
    b.run(60100);
    assert(b.r.phase==Ready && b.path.count==kCapacity && b.path.duration>=60000);
    assert(!b.r.enables && !b.r.mits);
    static Memory m;
    Store<Memory> store(m);
    assert(store.save(b.path)==1);
    b.path.clear();
    assert(store.load(b.path)==1 && b.path.count==kCapacity);
}

void drift() {
    Bench b;
    b.start();
    b.tick(Record);
    b.raw[3]+=31; // observed ~0.012 rad shift
    b.run(72000);
    assert(b.r.phase==Armed && b.r.count==kHistory);
    for (unsigned n=0; n<100; ++n) {
        ++b.raw[5];
        b.run(2);
    }
    assert(b.r.phase==Recording && b.path.rows[0].axis[5].raw==38948);
    b.tick(Finish);
    assert(b.r.phase==Ready && b.path.duration<1300);
}

void approach() {
    Bench b;
    b.teachPath();
    b.raw[0]=b.path.rows[0].axis[0].raw-1000;
    b.run(400);
    b.tick(ApproachPlay);
    assert(b.r.phase==Ready && b.r.reason==OffStart && !b.r.enables);
    const int offset[] = {-219,-165,321,66,236,14};
    for (unsigned i=0;i<6;++i) b.raw[i]=b.path.rows[0].axis[i].raw+offset[i];
    b.run(400);
    b.tick(Play);
    assert(b.r.phase==Enabling && !b.r.align_ms && b.r.enables==1);
    float prev=b.r.target[2];
    for (unsigned j=0;j<5300;++j) {
        b.tick();
        assert(b.r.phase==Enabling || b.r.phase==Align);
        assert(std::fabs(b.r.target[2]-prev)<0.000342f);
        prev=b.r.target[2];
    }
    b.run(500);
    assert(b.r.phase==Playing && b.r.align_ms==kApproachMs && b.r.settled_ms>=300);
    b.run(5000);
    assert(b.r.phase==Hold && !b.r.reason);
    Bench stuck;
    stuck.teachPath();
    stuck.origin();
    stuck.raw[2]+=200;
    stuck.run(400);
    stuck.tick(ApproachPlay);
    for (unsigned n=0; n<11000;++n) {
        if (stuck.last.type==arm_follow::Mit && stuck.last.frame.id==3) {
            const unsigned pos=stuck.path.rows[0].axis[2].raw+200;
            stuck.last.frame.data[0]=pos>>8;
            stuck.last.frame.data[1]=pos;
        }
        stuck.tick();
        assert(stuck.r.phase!=Playing);
    }
    assert(stuck.r.phase==Hold && stuck.r.reason==AlignTimeout && !stuck.r.replay_ms);
    stuck.tick(Play);
    assert(stuck.r.phase==Hold && stuck.r.reason==OffStart && stuck.r.axis==3);
}

void shiftedPlayback() {
    Bench b;
    const uint16_t first[] = {27687,34384,35208,35183,38516,38839};
    const float shift[] = {0,0,0.033510322f,0,0.090582588f,0};
    for (unsigned i=0;i<6;++i) b.raw[i]=first[i];
    b.start();
    b.tick(Record);
    b.run(1200);
    // Synthetic motion of the shifted joints using the measured start codes.
    for (unsigned n=0;n<500;++n) {
        ++b.raw[2];
        --b.raw[4];
        b.tick();
    }
    b.tick(Finish);
    b.origin();
    const uint32_t bytes=b.path.count*sizeof(Row);
    const uint32_t before=crc(b.path.rows,bytes);
    const auto duration=b.path.duration;
    const auto stretch=b.path.stretch;
    b.tick(Shift);
    b.tick(Shift);
    assert(b.r.shifted && !b.r.enabled && !b.r.enables);
    for (unsigned i=0;i<6;++i) assert(std::fabs(b.r.start_delta[i]+shift[i])<1e-6f);
    b.tick(Original);
    assert(!b.r.shifted && b.r.start_delta[2]==0 && b.r.start_delta[4]==0);
    b.tick(Shift);
    // The measured pose is outside the final tolerance, inside the approach
    // envelope. Exercise the translated endpoint throughout the approach.
    b.raw[2]=first[2]-44;
    b.raw[4]=first[4]+62;
    b.run(400);
    b.tick(Play);
    assert(b.r.phase==Enabling && !b.r.reason);
    b.run(kApproachMs+50);
    assert(b.r.phase==Align);
    for (unsigned i=0;i<6;++i)
        assert(std::fabs(b.r.target[i]-b.path.rows[0].axis[i].angle(i)-shift[i])<1e-6f);
    b.tick(Original);
    assert(b.r.reason==BadRequest && b.r.shifted);
    while (b.r.phase==Align) b.tick();
    assert(b.r.phase==Playing);
    const uint32_t epoch=b.now;
    for (unsigned n=0;n<10000 && b.r.phase==Playing;++n) {
        b.tick();
        assert(b.last.type==arm_follow::Mit);
        const unsigned i=b.last.frame.id-1;
        const float t=(b.now-epoch)/stretch-20;
        assert(std::fabs(b.r.target[i]-b.path.target(i,t)-shift[i])<1e-6f);
    }
    assert(b.r.phase==Hold && b.r.replay_ms==duration);
    for (unsigned i=0;i<6;++i)
        assert(std::fabs(b.r.target[i]-b.path.rows[b.path.count-1].axis[i].angle(i)-shift[i])<1e-6f);
    assert(before==crc(b.path.rows,bytes) && b.path.stretch==stretch);
    b.tick(Release);
    b.run(400);
    b.tick(Record);
    assert(!b.r.shifted && b.r.phase==Armed);
    Bench edge;
    edge.teachPath();
    edge.path.rows[edge.path.count/2].axis[4].raw=65270;
    edge.tick(Shift);
    assert(edge.r.reason==BadPath && edge.r.axis==5 && !edge.r.shifted && !edge.r.enables);
}

void trackingProtection() {
    // The unified image intentionally does not disable on powered position
    // error. A large lag must keep playing, while a serious drive/temperature
    // condition still latches and disables.
    Bench b;
    b.teachPath();
    b.origin();
    b.tick(Play);
    b.run(kApproachMs+700);
    assert(b.r.phase==Playing);
    b.drop=6;
    const unsigned raw=b.raw[5]+2000;
    uint8_t frame[8]={0x16,uint8_t(raw>>8),uint8_t(raw),0x7f,0xf7,0xff,25,24};
    b.c.rx(b.now,0,8,frame);
    b.tick();
    assert(b.r.phase==Playing && b.r.reason==Ok && b.r.enabled==kAll);
    b.drop=6;
    frame[6]=85;
    b.c.rx(b.now,0,8,frame);
    b.tick();
    assert(b.r.phase==Fault && b.r.reason==Hot);
    assert(b.last.type==arm_follow::DisableMotor);
    b.c.clearFault();
    assert(b.r.phase==Idle && b.r.reason==Ok && b.r.axis==0);
}

void repeatFromHold() {
    Bench b;
    b.start();
    b.tick(Record);
    b.run(1100);
    for (unsigned j=0; j<200; ++j) {
        ++b.raw[3];
        b.tick();
    }
    b.run(500);
    b.tick(Finish);
    assert(b.r.phase==Ready && b.r.quiet==kAll);
    b.tick(Play);
    unsigned mask=0;
    while (b.r.phase==Enabling) {
        if (b.last.type==arm_follow::EnableMotor) mask |= 1u<<(b.last.frame.id-1);
        b.tick();
    }
    assert(mask==kAll && b.r.enabled==kAll && b.r.phase==Align);
    b.run(kApproachMs-1);
    assert(b.r.phase==Align && b.r.replay_ms==0);
    b.run(5000);
    assert(b.r.phase==Hold && b.r.replay_ms==b.path.duration);
    const auto enables=b.r.enables, disables=b.r.disables;
    const float held=b.r.target[3];
    assert(std::fabs(b.r.start_delta[3])>kStartTolerance);
    b.tick(Play);
    assert(b.r.phase==Align && b.r.target[3]==held && !b.r.replay_ms);
    for (unsigned j=0; j<kApproachMs; ++j) {
        b.tick();
        assert(b.r.phase==Align && !b.r.replay_ms && b.last.type==arm_follow::Mit);
        assert(b.r.enabled==kAll && b.r.enables==enables && b.r.disables==disables);
    }
    b.run(800);
    assert(b.r.phase==Playing && b.r.settled_ms>=kSettleMs);
    b.run(4500);
    assert(b.r.phase==Hold && b.r.replay_ms==b.path.duration);
    // No automatic loop, no blind restart if feedback disappears.
    b.drop=5;
    b.run(25);
    b.tick(Play);
    assert(b.r.phase==Fault && b.r.reason==Timeout);
}

void approachRange() {
    assert(std::fabs(kApproachLimit-0.34906585f)<1e-7f);
    assert(approachDurationMs(kApproachLimit)==11636);
    assert(approachDurationMs(-kApproachLimit)==11636);
    assert(approachDurationMs(0)==5000);
    for (int sign : {-1,1}) {
        for (unsigned i=0; i<6; ++i) {
            Bench edge;
            edge.teachPath();
            edge.origin();
            const auto first=edge.raw[i];
            const auto counts=int(kApproachLimit*65535/(2*arm_follow::kProfile[i].pmax));
            // Test the adjacent representable encoder positions straddling 20 degrees.
            edge.raw[i]=first+sign*(counts+1);
            edge.run(400);
            edge.tick(Play);
            assert(edge.r.phase==Ready && edge.r.reason==OffStart && edge.r.axis==i+1);
            assert(!edge.r.enables && !edge.r.mits);
            edge.raw[i]=first+sign*counts;
            edge.run(400);
            assert(edge.r.phase==Ready && !edge.r.enables); // no deferred launch
            edge.tick(Play);
            edge.run(15);
            assert(edge.r.phase==Align && edge.r.align_ms>11600 && edge.r.align_ms<=11636);
            float prev=edge.r.target[i];
            for (unsigned j=0; j<edge.r.align_ms; ++j) {
                edge.tick();
                assert(edge.r.phase==Align && !edge.r.replay_ms);
                assert(std::fabs(edge.r.target[i]-prev) <= kApproachPeakRadS*0.006f+0.000003f);
                prev=edge.r.target[i];
            }
            edge.run(800);
            assert(edge.r.phase==Playing && edge.r.settled_ms>=kSettleMs);
        }
    }
}

void approachFromMeasuredPose() {
    Bench b;
    b.teachPath();
    b.origin();
    b.raw[3]+=485; // ID4 measured offset 0.186 rad
    b.raw[2]-=49;
    b.run(400);
    b.tick(Play);
    assert(b.r.phase==Enabling);
    b.raw[3]+=2; // position changed before the enable reply
    b.run(6);
    assert(b.r.phase==Align && b.r.enabled==kAll);
    assert(b.r.target[3]==b.r.position[3]);
    assert(b.r.align_ms==approachDurationMs(b.r.start_delta[3]));
    assert(b.r.align_ms>6200 && b.r.align_ms<6250);
    b.run(b.r.align_ms/2);
    for (unsigned i : {2u,3u}) {
        const float start=b.path.rows[0].axis[i].angle(i);
        const float delta=(i==3 ? 487 : -49)*2*arm_follow::kProfile[i].pmax/65535;
        assert(std::fabs(b.r.target[i]-start-delta/2)<0.0004f);
    }
    assert(!b.r.replay_ms);
    b.run(4000);
    assert(b.r.phase==Playing && b.r.settled_ms>=300);

    Bench moved;
    moved.teachPath();
    moved.origin();
    moved.raw[3]+=900;
    moved.run(400);
    moved.tick(Play);
    moved.raw[3]+=20;
    moved.run(15);
    assert(moved.r.phase==Fault && moved.r.reason==EnableFailed && !moved.r.replay_ms);
}

void alignmentWithoutQuiet() {
    Bench b;
    b.teachPath();
    b.origin();
    b.tick(Play);
    // The arm is already accepted for playback and is being enabled. Simulate
    // persistent loaded-motor velocity jitter while the positions stay at the
    // first frame. The alignment must complete on the position band alone;
    // otherwise an old AlignTimeout leaves Z looking like it "does nothing".
    b.velocity = 1792;
    b.run(6000);
    assert(b.r.phase==Playing && b.r.align_ms==kApproachMs);
    assert(b.r.quiet!=kAll); // jitter is genuinely present
    b.velocity = 2047;
}

void resumeFromIdle() {
    Bench b;
    b.teachPath(); // ends Ready with a full path in RAM
    b.run(350);
    b.now += 10000;
    b.c.resume(b.now);
    assert(b.r.phase==Releasing);
    b.run(350);
    assert(b.r.phase==Ready && !b.r.enabled && b.r.reason==Ok);
    assert(b.r.fresh==kAll && b.path.count>0);
    std::puts("PASS Teach re-entry through resume after a long Idle gap");
}

int main() {
    resumeFromIdle();
    repeatFromHold();
    approachRange();
    approachFromMeasuredPose();
    alignmentWithoutQuiet();
    trackingProtection();
    shiftedPlayback();
    approach();
    drift();
    recordAndReplay();
    persistence();
    faults();
    fullBuffer();
    std::puts("teach: capture, replay, limits, faults, restart and A/B storage passed");
}
