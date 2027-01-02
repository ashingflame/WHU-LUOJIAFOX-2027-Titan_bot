#include "usart.h"
#include "fdcan.h"

extern TIM_HandleTypeDef htim2;
extern DMA_HandleTypeDef hdma_usart10_rx;
void TIM2_IRQHandler(void) { HAL_TIM_IRQHandler(&htim2); }
void USART10_IRQHandler(void) { HAL_UART_IRQHandler(&huart10); }
void DMA2_Stream4_IRQHandler(void) { HAL_DMA_IRQHandler(&hdma_usart10_rx); }
void FDCAN1_IT0_IRQHandler(void) { HAL_FDCAN_IRQHandler(&hfdcan1); }
