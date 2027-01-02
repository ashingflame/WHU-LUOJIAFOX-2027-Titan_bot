#include "rm26_rx.hpp"
#include <cassert>
#include <cstdio>

int main(int argc, char** argv) {
    rm26::Status s{};
    rm26::Decoder rx;
    uint8_t a[39] = {
        0xa5,0x1e,0x00,0xa5,0xed,0x02,0x03,
        0,0,0x80,0x3f, 0,0,0,0xc0, 0,0,0,0x3f, 0,0,0x40,0x40,
        0,0,0x80,0x40, 0,0,0xa0,0x40, 0,0x3f,0,0x26,0xf0,0xff,0x0d,0xb6
    };
    uint8_t radio[21]{0xa9,0x53};
    append_CRC16_check_sum(radio, sizeof(radio));
    auto send = [&](uint32_t ms) { for (auto b : a) rx.feed(s, b, ms); };
    a[4] ^= 1; send(0); a[4] ^= 1;
    a[15] ^= 1; send(10); a[15] ^= 1;
    assert(!s.frames_0302 && s.crc8_errors && s.crc16_errors);
    for (unsigned i = 0; i < 18; ++i) rx.feed(s, a[i], 19);
    send(20);
    assert(s.frames_0302 == 1 && !s.fresh && s.q[1] == -2 && s.online == 63);
    send(60);
    assert(s.repeats == 1 && !s.fresh);
    a[35] = 24; a[36] = 0; append_CRC16_check_sum(a, sizeof(a));
    send(100);
    assert(s.fresh && s.advanced == 1);
    rx.tick(s, 260);
    assert(!s.fresh);
    a[34] = 0; append_CRC16_check_sum(a, sizeof(a));
    send(270);
    assert(s.rejected == 1 && !s.fresh);
    puts("PASS: RM26 CRC, truncated stream, duplicate, wrap, timeout, format");
    if (argc == 3) {
        FILE *src = fopen(argv[1], "rb"), *wire = fopen(argv[2], "rb");
        assert(src && wire);
        rm26::Status live{};
        rm26::Decoder reader;
        uint8_t raw[60];
        unsigned n = 0;
        while (fread(raw, 1, sizeof(raw), src) == sizeof(raw)) {
            assert(fread(a, 1, 39, wire) == 39);
            for (auto b : radio) reader.feed(live, b, 40*n);
            for (auto b : a) reader.feed(live, b, 40*n+1);
            assert(live.frames_0302 == n+1 && live.advanced == n);
            assert(!std::memcmp(raw, live.q, 24));
            assert(live.keys == raw[24] && live.online == raw[25] && live.flags == raw[26]);
            assert(live.source_ms == (raw[28] | raw[29] << 8));
            ++n;
        }
        assert(n > 1 && live.fresh && fgetc(wire) == EOF && !live.rejected);
        fclose(src);
        fclose(wire);
        printf("PASS: %u captured samples, 6 joint angles bit-exact, keys, mask, flags, tick16 match\n", n);
    }
    if (argc == 2) {
        FILE* f = fopen(argv[1], "rb");
        assert(f);
        rm26::Status live{};
        rm26::Decoder reader;
        for (unsigned i = 0; i < 250; ++i) {
            for (auto b : radio) reader.feed(live, b, 40*i);
            assert(fread(a, 1, 39, f) == 39);
            for (auto b : a) reader.feed(live, b, 40*i+1);
            assert(live.frames_0302 == i+1 && live.radio_frames == i+1 && live.advanced == i);
            assert(live.keys == (i & 7) && live.online == 63 && !live.flags);
            for (unsigned j = 0; j < 6; ++j) assert(live.q[j] == float(i+j)/128);
        }
        assert(fgetc(f) == EOF && !live.rejected && live.fresh);
        fclose(f);
        puts("PASS: 250/250 controller packets interleaved with 250 radio packets");
    }
}
