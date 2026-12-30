#include "app_gimbal.h"
#include "bridge.hpp"
#include "friction.hpp"
#include "fdcan.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "FreeRTOS.h"
#include "task.h"

namespace gimbal {
struct Status {
    Attitude imu{};
    MotorStatus wheels{};
    Command command{};
    uint32_t calibration = 0, imu_errors = 0, imu_sent = 0;
    uint32_t usb_rx = 0, usb_bad = 0, usb_tx = 0, usb_busy = 0;
    uint32_t pc_sent = 0, can_drops = 0, overruns = 0;
    bool pc_online = false, can1_ok = false, can3_ok = false;
};
}
extern "C" {
gimbal::Status g_gimbal_status{};
}

namespace {
using namespace gimbal;
using namespace heavy_link;
Friction friction;
Inbox inbox;
UsbStream usb;
Attitude attitude;
auto& status = g_gimbal_status;

void onFrame(FDCAN_HandleTypeDef* port, const FDCAN_RxHeaderTypeDef* header,
             const uint8_t* data, uint8_t len)
{
    if (port == &hfdcan3 && header->FDFormat == FDCAN_CLASSIC_CAN &&
        header->Identifier == kMotorRequest) {
        inbox.receive(data, len, HAL_GetTick());
    }
}

bool busOk(FDCAN_HandleTypeDef* port, uint32_t& lost)
{
    BspFdcanStats stats{};
    if (!bspFdcanGetStats(port, &stats)) { return false; }
    const bool ok = !stats.bus_off && !stats.recovering && stats.rx_lost == lost;
    lost = stats.rx_lost;
    return ok;
}

bool send(const Batch& batch)
{
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan3) < batch.size) {
        ++status.can_drops;
        return false;
    }
    for (unsigned i = 0; i < batch.size; ++i) {
        const auto& frame = batch.frames[i];
        if (!bspFdcanSend(&hfdcan3, frame.id, frame.bytes, 8)) {
            ++status.can_drops;
            return false;
        }
    }
    return true;
}

void sendUsb(const Attitude& sample)
{
    // The USB driver retains the accepted buffer until transfer completion.
    alignas(4) static uint8_t buffers[2][44]{};
    static unsigned next = 0;
    usbReport(buffers[next], sample);
    taskENTER_CRITICAL();
    if (CDC_Transmit_HS(buffers[next], kUsbTx) == USBD_OK) {
        next ^= 1U;
        ++status.usb_tx;
    } else {
        ++status.usb_busy;
    }
    taskEXIT_CRITICAL();
}

Attitude latestImu()
{
    MotorCriticalSection lock;
    Attitude sample = attitude;
    if (HAL_GetTick() - sample.tick >= kSampleTimeoutMs) { sample.valid = false; }
    return sample;
}

void waitPeriod(TickType_t& wake, TickType_t period)
{
    const auto now = xTaskGetTickCount();
    if (now - wake >= period) { wake = now; }
    vTaskDelayUntil(&wake, period);
}
} // namespace

void gimbal::publish(const Attitude& sample, uint32_t calibration, bool failure)
{
    MotorCriticalSection lock;
    status.calibration = calibration;
    if (failure) { ++status.imu_errors; }
    attitude = sample;
}

void Gimbal_Init()
{
    static_assert(configTICK_RATE_HZ == 1000U, "Gimbal requires 1 ms tick");
    static_assert(kBoardCan == 3 && kMotorCan == 1, "Check board pin configuration");
    if (!friction.init(&hfdcan1) || !bspFdcanAddObserver(onFrame)) { Error_Handler(); }
}

void Gimbal_Receive(const uint8_t* bytes, uint32_t size) { usb.receive(bytes, size, HAL_GetTick()); }
void Gimbal_Disconnect() { usb.disconnect(); }

// Strong definitions for the original MC02 task entries in Core/Src/freertos.c.
void MiniPC_Task(void const*)
{
    MX_USB_DEVICE_Init();
    auto wake = xTaskGetTickCount();
    for (;;) {
        const auto sample = latestImu();
        if (sample.valid) { sendUsb(sample); }
        waitPeriod(wake, 5);
    }
}

void Shoot_Task(void const*)
{
    auto wake = xTaskGetTickCount();
    uint32_t lost1 = 0, lost3 = 0, previous = HAL_GetTick();
    for (;;) {
        uint32_t now;
        {
            MotorCriticalSection lock;
            status.command = inbox.latest;
            now = HAL_GetTick();
        }
        status.can1_ok = busOk(&hfdcan1, lost1);
        status.can3_ok = busOk(&hfdcan3, lost3);
        const bool overrun = now - previous > 4;
        previous = now;
        if (overrun) { ++status.overruns; }
        friction.step(status.command, status.can1_ok && status.can3_ok && !overrun, now);
        status.wheels = friction.status;
        waitPeriod(wake, 2);
    }
}

void BoardLink_Task(void const*)
{
    auto wake = xTaskGetTickCount();
    bool imu_slot = true, pc_published = false;
    uint32_t last_frame = 0;
    for (;;) {
        // The template's CAN3 FIFO has four slots. Alternate complete groups.
        if (imu_slot) {
            status.imu = latestImu();
            if (status.imu.valid && send(imuBatch(status.imu))) { ++status.imu_sent; }
        } else {
            UsbStream::Packet pc;
            uint32_t now;
            {
                MotorCriticalSection lock;
                pc = usb.packet;
                now = HAL_GetTick();
            }
            status.usb_rx = pc.frames;
            status.usb_bad = pc.errors;
            status.pc_online = pc.valid && now - pc.tick < kPcExpiry;
            if ((status.pc_online && (!pc_published || last_frame != pc.frames)) ||
                (!status.pc_online && pc_published)) {
                if (send(pcBatch(pc, now))) {
                    last_frame = pc.frames;
                    pc_published = status.pc_online;
                    ++status.pc_sent;
                }
            }
        }
        imu_slot = !imu_slot;
        waitPeriod(wake, 2);
    }
}
