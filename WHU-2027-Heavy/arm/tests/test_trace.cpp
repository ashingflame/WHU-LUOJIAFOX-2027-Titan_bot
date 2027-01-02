#include "arm_trace.hpp"
#include <cassert>
#include <cstdio>
using namespace arm_trace;
static void test_round() {
    Log l{}; Capture c{};
    const uint32_t base=0xffff8000u;
    assert(!c.step(l,base,false,0,false));
    l.request=1; assert(!c.step(l,base,false,0,false));
    l.request=startKey;
    for (uint32_t i=0;i<duration;++i) {
        if(i==2000) l.request=startKey;
        const unsigned n=c.step(l,base+i,false,0,false);
        if (i%interval) {assert(!n);continue;}
        assert(n==i/interval%6+1);
        uint8_t tx[4]{};
        assert(dm_query::kStatusId==0x7ff && dm_query::make_request(n,tx));
        assert(tx[0]==n && !tx[1] && tx[2]==0xcc && !tx[3]);
        uint8_t data[8]={uint8_t(n),0x70,uint8_t(i)};
        c.reply(l,base+i+1,true,n==4?18:0,8,data);
        assert(l.count==i/interval+1 && l.sample[l.count-1].ms==i+1);
        assert(l.sample[l.count-1].node_pos==((n<<16)|0x7000u|uint8_t(i)));
    }
    assert(!c.step(l,base+duration,false,0,false) && l.state==Complete);
    assert(l.epoch==1 && l.sent==capacity && l.count==capacity);
    for(unsigned i=0;i<2000;++i) assert(!c.step(l,base+duration+i,false,0,false));
    l.request=startKey;
    assert(c.step(l,123,false,0,false)==1 && !l.count && l.epoch==2);
}
int main() {
    test_round();
    for(unsigned j=0;j<10;++j) {
        Log l{}; Capture c{}; l.request=startKey;
        assert(c.step(l,0,false,0,false)==1);
        uint8_t data[8]={1};
        if(j==0) c.step(l,10,false,0,false);
        if(j==1) c.step(l,1,true,0,false);
        if(j==2) c.step(l,1,false,1,false);
        if(j==3) {data[0]=0x11;c.reply(l,1,true,0,8,data);}
        if(j==4) c.reply(l,1,true,18,8,data);
        if(j==5) c.reply(l,1,true,0,4,data);
        if(j==6) c.reply(l,1,false,0,8,data);
        if(j==7) {data[0]=2;c.reply(l,1,true,0,8,data);}
        if(j==8) c.reply(l,10,true,0,8,data);
        if(j==9) c.fail(l,Tx);
        assert(l.state==Failed && l.reason && l.count==0);
        assert(!c.step(l,100,false,0,false) && l.sent==1);
    }
    puts("Trace tests passed");
}
