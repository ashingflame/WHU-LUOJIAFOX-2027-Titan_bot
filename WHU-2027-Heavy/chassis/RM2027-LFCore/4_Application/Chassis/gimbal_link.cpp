#include "gimbal_link.hpp"
#include "mechanism_config.hpp"

namespace chassis_app {
extern "C" {
GimbalLinkStatus g_gimbal_link{};
}

namespace {
heavy_link::PcReceiver receiver;
heavy_link::MotorRequest desired{};
uint32_t submitted = 0, previous = 0;
bool started = false;
uint8_t sequence = 0;
}

void requestGimbalWheels(const heavy_link::MotorRequest& request)
{
    MotorCriticalSection lock;
    desired = request;
    submitted = HAL_GetTick();
}

void receivePc(uint32_t id, const uint8_t* bytes, uint8_t length)
{
    if (kYawCan == 3) { receiver.feed(id, bytes, length, HAL_GetTick()); }
}

void serviceGimbalLink(bool healthy, bool remoteEnabled)
{
    if (kYawCan != 3) { return; }
    heavy_link::MotorRequest request;
    uint32_t now;
    {
        MotorCriticalSection lock;
        now = HAL_GetTick();
        g_gimbal_link.pc = receiver.read(now, healthy);
        if (!healthy || !remoteEnabled || kCan2MonitorOnly || now - submitted >= 30) {
            desired = {};
        }
        request = desired;
    }
    if (kCan2MonitorOnly) { return; }
    // Send stop without waiting for the next heartbeat. After a transmit fault
    // discard the previous request and require a fresh command.
    const bool mustStop = g_gimbal_link.last_request.enable && !request.enable;
    if (started && now - previous < 10 && !mustStop) { return; }
    started = true;
    previous = now;
    const auto frame = heavy_link::requestFrame(request, ++sequence);
    if (!bspFdcanSend(bspFdcanGetHandle(3), frame.id, frame.bytes, 8)) {
        ++g_gimbal_link.failures;
        MotorCriticalSection lock;
        desired = {};
        return;
    }
    ++g_gimbal_link.sent;
    g_gimbal_link.last_request = request;
}
} // namespace chassis_app
