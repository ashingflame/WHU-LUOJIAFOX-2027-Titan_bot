#include "app_chassis.h"
#include "chassis_bus.hpp"
#include "wheel_debug.hpp"
#include "fdcan.h"
#include "FreeRTOS.h"
#include "task.h"

using namespace chassis_app;

extern "C" {
WheelStatus g_wheel_status{};
}

namespace {
WheelBus wheels;
WheelController controller;
DebugInput input;
ChassisInput drive;
FDCAN_HandleTypeDef* bus = nullptr;

} // namespace

void Chassis_Init(void)
{
    switch (kWheelCan) {
    case 1: MX_FDCAN1_Init(); break;
    case 2: MX_FDCAN2_Init(); break;
    case 3: MX_FDCAN3_Init(); break;
    }
    bus = bspFdcanGetHandle(kWheelCan);
    if (!bus || !wheels.init(bus) || !initChassisIo()) {
        Error_Handler();
        return;
    }
    bspFdcanInitBus(bus);
}

void WheelDebug_Receive(const uint8_t* data, uint32_t length)
{
    input.receive(data, length, HAL_GetTick());
}

void WheelDebug_Disconnect(void)
{
    input.disconnect(HAL_GetTick());
}

void Chassis_Control(void)
{
    pollChassisIo(drive);
    const Feedback fb = wheels.feedback();
    Request debug;
    uint32_t mode;
    {
        MotorCriticalSection lock;
        debug = input.latest(HAL_GetTick());
        mode = input.mode();
    }
    const Request& request = drive.select(mode, debug, fb);
    const uint32_t now = HAL_GetTick();
    controller.update(request, fb, now);
    BspFdcanStats stats{};
    if (!bspFdcanGetStats(bus, &stats) || stats.bus_off || stats.recovering) {
        controller.stop(State::CanFault);
    } else if (stats.rx_frames != 0U && !wheels.transmit(controller.output())) {
        controller.stop(State::CanFault);
    }
    const uint32_t sequence = request.sequence;
    drive.onOutput(controller.output().state);
    // USB 任务优先级较低，读状态时进入临界区，SWD 可直接观察同名变量。
    g_wheel_status = {now, sequence, kWheelCan, fb, controller.output(),
                      stats.rx_lost, stats.tx_failed, stats.bus_off, drive.status()};
}

void Control_Task(void const* argument)
{
    (void)argument;
    static_assert(configTICK_RATE_HZ == 1000U, "Chassis timing assumes a 1 ms tick");
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        Chassis_Control();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPeriodMs));
    }
}
