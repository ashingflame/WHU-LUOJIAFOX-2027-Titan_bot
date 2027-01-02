#pragma once
#include "stm32h7xx_hal.h"
extern UART_HandleTypeDef huart7;
void MX_UART7_Init();
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef*);

extern UART_HandleTypeDef huart10;
void MX_USART10_UART_Init();
constexpr int HAL_BUSY = 2;
inline void SCB_CleanDCache_by_Addr(uint32_t*, int32_t) {}
int HAL_UART_Transmit_DMA(UART_HandleTypeDef*, const uint8_t*, uint16_t);
extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef*);
