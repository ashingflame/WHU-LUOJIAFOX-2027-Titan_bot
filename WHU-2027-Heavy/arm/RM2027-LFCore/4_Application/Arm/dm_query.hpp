#pragma once
#include <cstdint>

namespace dm_query {
// dmBots motor-control-routine, Motor_Control::refresh_motor_status (classic CAN).
constexpr uint32_t kStatusId = 0x7ff;
constexpr uint32_t kStart = 0x444d0006;
constexpr unsigned kAttempts = 18;
inline bool make_request(unsigned node, uint8_t (&data)[4]) {
    if (node < 1 || node > 6) return false;
    data[0] = static_cast<uint8_t>(node);
    data[1] = 0;
    data[2] = 0xcc;
    data[3] = 0;
    return true;
}
struct Reply {
    uint32_t feedback_id, count, status, pos_raw, vel_raw, torque_raw, t_mos, t_rotor;
};
struct Survey {
    uint32_t trigger, attempts, queued, tx_ok, tx_failed, done, mask, unmatched;
    Reply axis[6];
    void record(unsigned requested, uint32_t feedback_id, const uint8_t* d, uint32_t dlc,
                uint32_t elapsed_ms) volatile {
        if (requested < 1 || requested > 6 || dlc != 8 || elapsed_ms > 25 ||
            (d[0] & 15u) != requested) { ++unmatched; return; }
        auto& r = axis[requested-1];
        r.feedback_id = feedback_id;
        r.status = d[0] >> 4;
        r.pos_raw = (d[1] << 8) | d[2];
        r.vel_raw = (d[3] << 4) | (d[4] >> 4);
        r.torque_raw = ((d[4] & 15u) << 8) | d[5];
        r.t_mos = d[6];
        r.t_rotor = d[7];
        ++r.count;
        mask |= 1u << (requested-1);
    }
};
static_assert(sizeof(Survey) == 56*4, "SWD layout");
}
