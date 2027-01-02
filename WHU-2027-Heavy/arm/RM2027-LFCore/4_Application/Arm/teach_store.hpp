#pragma once
#include "teach_path.hpp"
#include <cstddef>

namespace teach {
constexpr uint32_t kSectorBytes = 128 * 1024;
constexpr uint32_t kMagic = 0x48434154, kFormat = 1, kCommit = 0x454e4f44;
constexpr uint32_t kMinRows = 16;
struct Header {
    uint32_t magic, format, generation, count, data_crc, period, row_bytes, header_crc;
};
static_assert(sizeof(Header) == 32, "one H723 flash word");
static_assert(64 + sizeof(Path) < kSectorBytes, "trajectory exceeds sector");

inline uint32_t crc(const void* data, uint32_t size) {
    auto p = static_cast<const uint8_t*>(data);
    uint32_t c = ~0u;
    while (size--) {
        c ^= *p++;
        for (unsigned b = 0; b < 8; ++b)
            c = (c >> 1) ^ ((c & 1u) ? 0xedb88320u : 0u);
    }
    return ~c;
}

// Sector layout: header, commit word (programmed last), packed rows.
// Both read and write run only while all drives have confirmed disabled.
template<class Device> class Store {
    Device& dev;
    Header h[2]{};

    bool valid(unsigned slot) {
        auto& a = h[slot];
        const auto p = dev.data(slot);
        std::memcpy(&a, p, sizeof(a));
        uint32_t done[8];
        std::memcpy(done, p+32, sizeof(done));
        return a.magic == kMagic && a.format == kFormat && a.generation &&
               a.period == kPeriod && a.row_bytes == sizeof(Row) &&
               a.count >= kMinRows && a.count <= kCapacity &&
               a.header_crc == crc(&a, offsetof(Header, header_crc)) &&
               done[0] == kCommit && done[1] == a.header_crc &&
               a.data_crc == crc(p+64, a.count*sizeof(Row));
    }

    int latest() {
        const bool a = valid(0), b = valid(1);
        if (!a) return b ? 1 : -1;
        return b && h[1].generation > h[0].generation ? 1 : 0;
    }

    bool writable(unsigned slot) const {
        if (h[slot].magic == kMagic && h[slot].format == kFormat &&
            h[slot].header_crc == crc(&h[slot], offsetof(Header, header_crc))) return true;
        const auto p = dev.data(slot);
        for (unsigned i = 0; i < kSectorBytes; ++i)
            if (p[i] != 0xff) return false;
        return true;
    }

public:
    explicit Store(Device& d) : dev(d) {}
    uint32_t save(const Path& path) {
        if (!dev.available() || path.count < kMinRows || path.count > kCapacity) return 0;
        const int current = latest();
        unsigned slot = current == 0 ? 1 : 0;
        if (!writable(slot)) {
            if (current >= 0 || !writable(1)) return 0;
            slot = 1;
        }
        const uint32_t gen = current < 0 ? 1 : h[current].generation + 1;
        const uint32_t bytes = path.count * sizeof(Row);
        Header a{kMagic, kFormat, gen, path.count, crc(path.rows,bytes), kPeriod, sizeof(Row), 0};
        a.header_crc = crc(&a, offsetof(Header,header_crc));
        const uint32_t done[8] = {kCommit, a.header_crc};
        if (!gen || !dev.begin()) return 0;
        const bool ok = dev.erase(slot) && dev.write(slot,0,&a,32) &&
                        dev.write(slot,64,path.rows,bytes) &&
                        dev.write(slot,32,done,32);
        const bool locked = dev.end();
        return ok && locked && valid(slot) && h[slot].generation == gen ? gen : 0;
    }

    uint32_t load(Path& path) {
        if (!dev.available()) return 0;
        const int slot = latest();
        if (slot < 0) return 0;
        path.clear();
        const auto p = dev.data(slot) + 64;
        for (unsigned n = 0; n < h[slot].count; ++n) {
            Row row;
            std::memcpy(&row,p + n*sizeof(Row),sizeof(Row));
            if (!path.append(row)) { path.clear(); return 0; }
        }
        return h[slot].generation;
    }

    // Load a specific generation. The unified Z playback can therefore keep
    // playing take 3 after take 4 becomes the newest record.
    uint32_t loadGeneration(Path& path, uint32_t generation) {
        if (!dev.available() || !generation) return 0;
        for (unsigned slot = 0; slot < 2; ++slot) {
            if (!valid(slot) || h[slot].generation != generation) continue;
            path.clear();
            const auto p = dev.data(slot) + 64;
            for (unsigned n = 0; n < h[slot].count; ++n) {
                Row row;
                std::memcpy(&row,p + n*sizeof(Row),sizeof(Row));
                if (!path.append(row)) { path.clear(); return 0; }
            }
            return h[slot].generation;
        }
        return 0;
    }
};
} // namespace teach
