#pragma once
#include "stm32h7xx_hal.h"
extern UART_HandleTypeDef huart7;
void MX_UART7_Init();
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef*);
