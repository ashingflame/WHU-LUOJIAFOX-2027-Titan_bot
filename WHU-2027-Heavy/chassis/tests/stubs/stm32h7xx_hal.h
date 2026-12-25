#pragma once
#include <stdint.h>
struct FDCAN_HandleTypeDef { int port; };
struct FDCAN_RxHeaderTypeDef {};
inline uint32_t __get_PRIMASK() { return 0; }
inline void __disable_irq() {}
inline void __DMB() {}
inline void __set_PRIMASK(uint32_t) {}
uint32_t HAL_GetTick();
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef*);
void Error_Handler();
