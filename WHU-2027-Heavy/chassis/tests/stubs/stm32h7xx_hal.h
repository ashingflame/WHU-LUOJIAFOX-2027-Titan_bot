#pragma once
#include <stdint.h>
struct FDCAN_HandleTypeDef { int port; };
constexpr uint32_t FDCAN_CLASSIC_CAN = 0;
struct FDCAN_RxHeaderTypeDef { uint32_t Identifier, FDFormat; };
struct DMA_HandleTypeDef { uint32_t remaining; };
struct UART_HandleTypeDef { DMA_HandleTypeDef* hdmarx; };
constexpr int HAL_OK = 0;
inline uint32_t __HAL_DMA_GET_COUNTER(DMA_HandleTypeDef* d) { return d->remaining; }
inline void SCB_InvalidateDCache_by_Addr(uint32_t*, int32_t) {}
inline void SCB_CleanInvalidateDCache_by_Addr(uint32_t*, int32_t) {}
int HAL_UART_Receive_DMA(UART_HandleTypeDef*, uint8_t*, uint16_t);
int HAL_UART_AbortReceive(UART_HandleTypeDef*);
inline uint32_t __get_PRIMASK() { return 0; }
inline void __disable_irq() {}
inline void __DMB() {}
inline void __set_PRIMASK(uint32_t) {}
extern "C" uint32_t HAL_GetTick();
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef*);
void Error_Handler();
