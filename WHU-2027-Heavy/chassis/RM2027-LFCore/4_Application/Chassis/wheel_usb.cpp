#include "app_chassis.h"
#include "wheel_debug.hpp"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

namespace {
using namespace chassis_app;
constexpr size_t kBufferSize = 384;

// CDC 异步发送期间缓冲区不可改写。仅在提交成功后切换写入区。
void report(const WheelStatus& s)
{
    static char buffers[2][kBufferSize];
    static uint8_t next = 0;
    char* text = buffers[next];
    int used = snprintf(text, kBufferSize,
        "t=%lu seq=%lu CAN%u %s online=%02X active=%02X lost=%lu fail=%lu bo=%d"
        " rc=%u rc_ms=%lu arm=%u follow=%u yaw_can=%u yaw_ms=%lu yaw_cdeg=%ld wz_mrad_s=%ld",
        static_cast<unsigned long>(s.tick_ms), static_cast<unsigned long>(s.sequence),
        unsigned(s.can), stateName(s.output.state), unsigned(s.feedback.online),
        unsigned(s.output.active), static_cast<unsigned long>(s.rx_lost),
        static_cast<unsigned long>(s.tx_failed), int(s.bus_off),
        unsigned(s.follow.rc_mode), static_cast<unsigned long>(s.follow.rc_age_ms),
        unsigned(s.follow.armed), unsigned(s.follow.active), unsigned(s.follow.yaw_can),
        static_cast<unsigned long>(s.follow.yaw_age_ms), static_cast<long>(s.follow.yaw_deg * 100.0f),
        static_cast<long>(s.follow.command.wz_rad_s * 1000.0f));
    if (used < 0 || size_t(used) >= kBufferSize) { return; }
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        const int n = snprintf(text + used, kBufferSize - used,
            " %u=%d/%d/%d/%u/%u", unsigned(i + 1), s.output.target[i], s.feedback.rpm[i],
            s.output.current[i], unsigned(s.feedback.temperature[i]), unsigned(s.feedback.error[i]));
        if (n < 0 || size_t(used + n) >= kBufferSize - 2U) { return; }
        used += n;
    }
    text[used++] = '\r';
    text[used++] = '\n';
    taskENTER_CRITICAL();
    if (CDC_Transmit_HS(reinterpret_cast<uint8_t*>(text), static_cast<uint16_t>(used)) == USBD_OK) {
        next ^= 1U;
    }
    taskEXIT_CRITICAL();
}
} // namespace

void WheelDebug_Task(void const* argument)
{
    (void)argument;
    MX_USB_DEVICE_Init();
    for (;;) {
        WheelStatus snapshot;
        taskENTER_CRITICAL();
        snapshot = g_wheel_status;
        taskEXIT_CRITICAL();
        report(snapshot);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
