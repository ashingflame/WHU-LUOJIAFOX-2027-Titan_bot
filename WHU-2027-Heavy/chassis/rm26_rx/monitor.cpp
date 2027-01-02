// Dedicated receiver image. No RTOS tasks, CAN initialization, PWM, or motor outputs. Optional USART10 relay.
#include "main.h"
#include "rm26_rx.hpp"

extern "C" void SystemClock_Config(void);
extern "C" void SysTick_Handler(void) { HAL_IncTick(); }
volatile rm26::Status g_rm26{};
static rm26::Decoder parser;
#ifdef RM26_RELAY
#include "relay.hpp"
volatile rm26::TxStats g_arm_tx{};
static rm26::Relay relay;
#endif

int main() {
    HAL_Init();
    SystemClock_Config();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_UART7_CLK_ENABLE();
    GPIO_InitTypeDef pin{};
    pin.Pin = GPIO_PIN_7;
    pin.Mode = GPIO_MODE_AF_PP;
    pin.Pull = GPIO_PULLUP;
    pin.Alternate = GPIO_AF7_UART7;
    HAL_GPIO_Init(GPIOE, &pin);
    UART_HandleTypeDef uart{};
    uart.Instance = UART7;
    uart.Init.BaudRate = 921600;
    uart.Init.WordLength = UART_WORDLENGTH_8B;
    uart.Init.StopBits = UART_STOPBITS_1;
    uart.Init.Parity = UART_PARITY_NONE;
    uart.Init.Mode = UART_MODE_RX;
    uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    uart.Init.OverSampling = UART_OVERSAMPLING_16;
    uart.Init.ClockPrescaler = UART_PRESCALER_DIV1;
    if (HAL_UART_Init(&uart) != HAL_OK) Error_Handler();
#ifdef RM26_RELAY
    __HAL_RCC_USART10_CLK_ENABLE();
    pin.Pin = GPIO_PIN_3;
    pin.Alternate = GPIO_AF11_USART10;
    HAL_GPIO_Init(GPIOE, &pin);
    UART_HandleTypeDef tx{};
    tx.Instance = USART10;
    tx.Init = uart.Init;
    tx.Init.Mode = UART_MODE_TX;
    tx.Init.BaudRate = 115200;
    if (HAL_UART_Init(&tx) != HAL_OK) Error_Handler();
#endif
    g_rm26.ready = 1;
    for (;;) {
        const uint32_t now = HAL_GetTick();
        parser.tick(g_rm26, now);
        const uint32_t sr = UART7->ISR;
        if (sr & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE)) {
            ++g_rm26.uart_errors;
            UART7->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
            if (sr & USART_ISR_RXNE_RXFNE) (void)UART7->RDR;
            parser.reset();
        } else if (sr & USART_ISR_RXNE_RXFNE) {
#ifdef RM26_RELAY
            if (const auto* frame = parser.accept(g_rm26, uint8_t(UART7->RDR), now))
                relay.offer(g_arm_tx, frame, now);
#else
            parser.feed(g_rm26, uint8_t(UART7->RDR), now);
#endif
        }
#ifdef RM26_RELAY
        uint8_t byte;
        if ((USART10->ISR & USART_ISR_TXE_TXFNF) && relay.next(g_arm_tx, now, byte))
            USART10->TDR = byte;
#endif
    }
}
