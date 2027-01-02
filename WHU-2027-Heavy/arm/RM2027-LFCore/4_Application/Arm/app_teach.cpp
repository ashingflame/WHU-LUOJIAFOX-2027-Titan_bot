#include "app_arm.h"
#include "arm_teach.hpp"
#include "dvc_ws2812.h"
#include "fdcan.h"
#include "FreeRTOS.h"
#include "task.h"

volatile uint32_t g_teach_request = 0;
volatile teach::Report g_teach{};
teach::Path g_teach_path{};

namespace {
using namespace teach;
Controller ctl(g_teach_path);
uint32_t pending = 0;
static_assert(FLASH_SECTOR_SIZE == kSectorBytes && FLASH_NB_32BITWORD_IN_FLASHWORD == 8,
              "Only for the MC02 STM32H723XG");

class Flash {
public:
    bool available() const {
        return *reinterpret_cast<volatile uint16_t*>(FLASH_SIZE_DATA_REGISTER) == 1024;
    }
    const uint8_t* data(unsigned slot) const {
        return reinterpret_cast<const uint8_t*>(0x080c0000u + slot*kSectorBytes);
    }
    bool begin() {
        if (HAL_FLASH_Unlock() != HAL_OK) return false;
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);
        return true;
    }
    bool erase(unsigned slot) {
        if (slot > 1) return false;
        FLASH_EraseInitTypeDef e{};
        e.TypeErase = FLASH_TYPEERASE_SECTORS;
        e.Banks = FLASH_BANK_1;
        e.Sector = FLASH_SECTOR_6 + slot;
        e.NbSectors = 1;
        e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
        uint32_t error;
        return HAL_FLASHEx_Erase(&e, &error) == HAL_OK;
    }
    bool write(unsigned slot, uint32_t offset, const void* src, uint32_t length) {
        if (slot > 1 || offset % 32 || offset > kSectorBytes || length > kSectorBytes-offset)
            return false;
        auto p = static_cast<const uint8_t*>(src);
        for (uint32_t n=0; n<length; n+=32) {
            alignas(32) uint32_t word[8];
            std::memset(word,0xff,32);
            std::memcpy(word,p+n,length-n < 32 ? length-n : 32);
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                reinterpret_cast<uint32_t>(data(slot)+offset+n),
                reinterpret_cast<uint32_t>(word)) != HAL_OK) return false;
        }
        return true;
    }
    bool end() {
        const bool ok = HAL_FLASH_Lock() == HAL_OK;
        SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(0x080c0000u),2*kSectorBytes);
        return ok;
    }
};

void send(const arm_follow::Frame& f) {
    FDCAN_TxHeaderTypeDef h{};
    h.Identifier = f.id;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = f.dlc == 4 ? FDCAN_DLC_BYTES_4 : FDCAN_DLC_BYTES_8;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,&h,f.data) != HAL_OK) ctl.fail(Tx);
    else pending = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
}

void publish() {
    std::memcpy(const_cast<Report*>(&g_teach), &ctl.r, sizeof(Report));
    static uint32_t last = ~0u;
    const uint32_t phase = ctl.r.phase;
    if (phase == last) return;
    last = phase;
    const uint32_t rgb[] = {
        0x100020,0x401000,0x000040,0x003030,0x004000,0x200040,
        0x402000,0x402000,0x404000,0x303030,0x400000,0x400020
    };
    const uint32_t c = rgb[phase];
    ws2812_write_rgb(c>>16,c>>8,c);
}

void poll(uint32_t now) {
    const bool lost = __HAL_FDCAN_GET_FLAG(&hfdcan1,FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
    if (lost) __HAL_FDCAN_CLEAR_FLAG(&hfdcan1,FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
    for (unsigned n=0; n<16 && HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1,FDCAN_RX_FIFO0); ++n) {
        FDCAN_RxHeaderTypeDef h{};
        uint8_t d[64];
        if (HAL_FDCAN_GetRxMessage(&hfdcan1,FDCAN_RX_FIFO0,&h,d) != HAL_OK) break;
        if (h.IdType == FDCAN_STANDARD_ID && h.RxFrameType == FDCAN_DATA_FRAME &&
            h.FDFormat == FDCAN_CLASSIC_CAN) ctl.rx(now,h.Identifier,h.DataLength,d);
    }
    if (pending) {
        if (HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1,pending)) {
            HAL_FDCAN_AbortTxRequest(&hfdcan1,pending);
            ctl.fail(Tx);
        } else if (!(FDCAN1->TXBTO & pending)) ctl.fail(Tx);
        pending = 0;
    }
    const uint32_t ecr = FDCAN1->ECR;
    const bool ok = !lost && !(FDCAN1->PSR & (FDCAN_PSR_BO|FDCAN_PSR_EP)) &&
                    (ecr & 0xffu)<96 && ((ecr>>8)&0x7fu)<96;
    const uint32_t cmd = g_teach_request;
    if (cmd) g_teach_request = 0;
    const auto a = ctl.step(now,cmd,ok,HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1)>0);
    if (a.type != arm_follow::NoAction) send(a.frame);
    publish();
}
} // namespace

extern "C" void Arm_Init(void) {
    MX_FDCAN1_Init();
    hfdcan1.Init.AutoRetransmission = DISABLE;
    hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_ACCEPT_IN_RX_FIFO0,FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan1) != HAL_OK) Error_Handler();
}

extern "C" void ArmMonitor_Task(void const*) {
    ws2812_init();
    TickType_t wake = xTaskGetTickCount();
    uint32_t last = HAL_GetTick()-1;
    for (;;) {
        const uint32_t now = HAL_GetTick();
        if (now != last) {
            last = now;
            poll(now);
            if (ctl.r.phase == teach::Storage) {
                Flash flash;
                ctl.storage(flash);
                last = HAL_GetTick();
                ctl.resume(last);
                wake = xTaskGetTickCount();
            }
        }
        vTaskDelayUntil(&wake,pdMS_TO_TICKS(1));
    }
}
