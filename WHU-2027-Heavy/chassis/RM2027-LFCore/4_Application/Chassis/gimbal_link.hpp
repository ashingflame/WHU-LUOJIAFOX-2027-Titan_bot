#pragma once
#include "board_link.hpp"

namespace chassis_app {
struct GimbalLinkStatus {
    heavy_link::PcStatus pc{};
    heavy_link::MotorRequest last_request{};
    uint32_t sent = 0, failures = 0;
};
extern "C" GimbalLinkStatus g_gimbal_link;

// Chassis application input. No automatic binding to radio keys or MiniPC data.
// A new request must be submitted periodically. A false enable cancels it.
void requestGimbalWheels(const heavy_link::MotorRequest& request);
void receivePc(uint32_t id, const uint8_t* bytes, uint8_t length);
void serviceGimbalLink(bool healthy, bool remoteEnabled);
} // namespace chassis_app
