#include "chassis_input.hpp"
#include "vt13.hpp"
#include "arm_forward.hpp"
#include "yaw_link.h"
#include "imu_receiver.hpp"
#include "gimbal_link.hpp"
#include "mechanism_config.hpp"
#include "dma.h"
#include "fdcan.h"
#include "usart.h"

namespace {
using namespace chassis_app;

FDCAN_HandleTypeDef* yaw_bus = nullptr;
struct YawSample {
    uint32_t ms = 0;
    uint16_t sequence = 0;
    int32_t cdeg = 0;
    bool initialized = false, pending = false, invalid = false;
};
YawSample yaw{};
uint32_t last_lost = 0;

void onBoardFrame(FDCAN_HandleTypeDef* bus, const FDCAN_RxHeaderTypeDef* header,
           const uint8_t* data, uint8_t length)
{
    if (bus != yaw_bus || header->FDFormat != FDCAN_CLASSIC_CAN) { return; }
    if (header->Identifier != HEAVY_YAW_CAN_ID) {
        receivePc(header->Identifier, data, length);
        if (kMechanismsEnabled) { receiveImu(header->Identifier, data, length); }
        return;
    }
    int32_t cdeg;
    uint16_t sequence;
    if (!data || length != HEAVY_YAW_DLC || !heavy_yaw_unpack(data, &cdeg, &sequence)) {
        yaw.invalid = true;
        return;
    }
    const uint32_t now = HAL_GetTick();
    // 无符号差处理序号回绕。重复、倒序帧不续期。断流后允许云台板重新起号。
    const uint16_t delta = uint16_t(sequence - yaw.sequence);
    if (yaw.initialized && (delta == 0 || (delta >= 0x8000 && now - yaw.ms < kYawTimeoutMs))) {
        return;
    }
    yaw.ms = now;
    yaw.sequence = sequence;
    yaw.cdeg = cdeg;
    yaw.initialized = yaw.pending = true;
}

// UART7 已由 CubeMX 配置为 921600 8N1、循环 DMA。每 2 ms 最多约 185 B。
// 独占完整缓存行，读取前按 Cortex-M7 D-Cache 规则失效。
alignas(32) uint8_t radio_buffer[512];
uint16_t cursor = 0;
uint32_t last_poll_ms = 0;
bool first_poll = true;
volatile bool uart_error = false;
Vt13Receiver receiver;

bool startRadio()
{
    cursor = 0;
    receiver.reset();
    last_poll_ms = HAL_GetTick();
    first_poll = true;
    SCB_CleanInvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(radio_buffer), sizeof(radio_buffer));
    return HAL_UART_Receive_DMA(&huart7, radio_buffer, sizeof(radio_buffer)) == HAL_OK;
}

void readRadio(ChassisInput& input)
{
    if (uart_error) {
        ++g_arm_relay.uart7_errors;
        discardArmPending();
        input.invalidateRadio();
        uart_error = false;
        if (HAL_UART_AbortReceive(&huart7) != HAL_OK || !startRadio()) { uart_error = true; }
        return;
    }
    const uint32_t now = HAL_GetTick();
    const uint16_t end = (sizeof(radio_buffer) - __HAL_DMA_GET_COUNTER(huart7.hdmarx)) % sizeof(radio_buffer);
    if (now - last_poll_ms >= 5U) {
        // DMA 先于调度器启动。首次轮询过晚只丢弃旧数据，运行中超时则撤销使能。
        cursor = end;
        receiver.reset();
        discardArmPending();
        if (!first_poll) { ++g_arm_relay.dma_gaps; input.invalidateRadio(); }
    }
    first_poll = false;
    last_poll_ms = now;
    if (cursor == end) { return; }
    SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(radio_buffer), sizeof(radio_buffer));
    while (cursor != end) {
        receiver.feed(radio_buffer[cursor], input, now);
        cursor = (cursor + 1U) % sizeof(radio_buffer);
    }
}
} // namespace

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* uart)
{
    if (uart == &huart7) { uart_error = true; }
    if (uart == &huart10) { armTxError(); }
}

namespace chassis_app {
bool initChassisIo()
{
    MX_DMA_Init();
    MX_UART7_Init();
    if (!kCan2MonitorOnly) MX_USART10_UART_Init();
    if (kYawCan == 2) { MX_FDCAN2_Init(); }
    else { MX_FDCAN3_Init(); }
    yaw_bus = bspFdcanGetHandle(kYawCan);
    if (!yaw_bus || !bspFdcanAddObserver(onBoardFrame) || !startRadio()) { return false; }
    bspFdcanInitBus(yaw_bus);
    return true;
}

bool pollChassisIo(ChassisInput& input)
{
    readRadio(input);
    serviceArmTx(HAL_GetTick());
    YawSample sample;
    {
        MotorCriticalSection lock;
        sample = yaw;
        yaw.invalid = yaw.pending = false;
    }
    BspFdcanStats stats{};
    const bool healthy = bspFdcanGetStats(yaw_bus, &stats) && !stats.bus_off && !stats.recovering
                         && stats.rx_lost == last_lost;
    last_lost = stats.rx_lost;
    if (!healthy) {
        input.invalidateYaw();
    } else if (sample.invalid) {
        input.invalidateYaw();
    } else if (sample.pending) {
        input.receiveYaw(sample.cdeg * 0.01f, sample.sequence, sample.ms);
    }
    return healthy;
}

} // namespace chassis_app
