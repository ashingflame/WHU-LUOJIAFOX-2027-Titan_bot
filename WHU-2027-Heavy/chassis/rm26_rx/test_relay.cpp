#define RM26_RELAY
#include "rm26_rx.hpp"
#include "relay.hpp"
#include "../../shared/arm_link.hpp"
#include <cassert>
#include <cstdio>

int main(int argc, char** argv) {
    rm26::Status s{};
    rm26::Decoder rx;
    rm26::TxStats stats{};
    rm26::Relay relay;
    arm_link::Receiver arm;
    uint8_t radio[21] = {0xa9,0x53};
    append_CRC16_check_sum(radio, 21);
    uint8_t a[39] = {0xa5,30,0,0,0,2,3};
    a[32] = 63;
    a[34] = 0x26;
    append_CRC8_check_sum(a, 5);
    auto receive = [&](const uint8_t* data, unsigned n, unsigned ms) {
        for (unsigned i=0; i<n; ++i)
            if (auto* frame = rx.accept(s, data[i], ms)) relay.offer(stats, frame, ms);
    };
    FILE* f = argc > 1 ? fopen(argv[1], "rb") : nullptr;
    assert(argc == 1 || f);
    uint8_t b;
    unsigned count = 0;
    while (true) {
        unsigned now = count*40;
        if (f) {
            size_t n = fread(a, 1, 39, f);
            if (!n) { assert(feof(f)); break; }
            assert(n == 39);
        } else {
            if (count == 32) break;
            a[35] = now;
            a[36] = now >> 8;
            append_CRC16_check_sum(a,39);
        }
        receive(radio, 21, now);
        a[37] ^= 1;
        receive(a,39,now);
        a[37] ^= 1;
        receive(a,39,now);
        receive(a,39,now);
        for (unsigned i=0; i<39; ++i) {
            assert(relay.next(stats,now+i/11,b) && b == a[i]);
            assert(arm.feed(b, now+i/11) == (i==38));
        }
        assert(!relay.next(stats,now+4,b));
        assert(!std::memcmp(arm.sample.q, a+7, 24) && arm.sample.online == a[32]);
        assert(arm.sample.source_ms == unsigned(a[35]+256*a[36]));
        assert(arm.transport_fresh(now+4) == (count>0));
        ++count;
    }
    if (f) fclose(f);
    assert(count>1 && stats.submitted == count && stats.offered == count);
    assert(s.repeats == count && s.radio_frames == count && s.crc16_errors == count);
    assert(!arm.transport_fresh(count*40+160));
    relay.offer(stats,a,0);
    assert(relay.next(stats,0,b));
    relay.offer(stats,a,1);
    a[1] = 9;
    relay.offer(stats,a,2);
    for (unsigned i=1;i<39;++i) assert(relay.next(stats,3,b) && b == (i==1 ? 30 : a[i]));
    assert(relay.next(stats,3,b) && relay.next(stats,3,b) && b == 9);
    while (relay.next(stats,4,b)) {}
    relay.offer(stats,a,10);
    assert(!relay.next(stats,50,b) && stats.expired==1 && stats.replaced==1);
    printf("PASS: %u exact RM26 frames, interleaved radio, corrupt CRC, duplicate, expiry and busy TX\n",count);
}
