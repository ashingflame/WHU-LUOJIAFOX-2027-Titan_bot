#include "dvc_ws2812.h"
#include "stm32h7xx_hal.h"

namespace {
// 限制单颗灯亮度，避免满功率刺眼（0~255）。
constexpr uint8_t kBrightness = 64;

uint32_t cyclesForNs(uint32_t ns)
{
    return static_cast<uint32_t>((static_cast<uint64_t>(SystemCoreClock) * ns) / 1000000000ULL);
}

inline void pinHigh()
{
    GPIOA->BSRR = GPIO_PIN_7;
}

inline void pinLow()
{
    GPIOA->BSRR = static_cast<uint32_t>(GPIO_PIN_7) << 16U;
}
} // namespace

void ws2812_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef gpio{};
    gpio.Pin = GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);
    pinLow();

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    // 上电先保持低电平复位 80 us (>50 us)，再发一帧全黑。
    const uint32_t resetStart = DWT->CYCCNT;
    while (static_cast<uint32_t>(DWT->CYCCNT - resetStart) < cyclesForNs(80000)) {
    }
    ws2812_write_rgb(0, 0, 0);
}

bool ws2812_write_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    const auto scale = [](uint8_t v) -> uint32_t {
        return (static_cast<uint32_t>(v) * kBrightness) / 255U;
    };
    // WS2812 线序为 G、R、B，各 8 位，高位先发。
    const uint32_t grb = (scale(g) << 16U) | (scale(r) << 8U) | scale(b);
    const uint32_t bitPeriodCycles = cyclesForNs(1250); // 1.25 us
    const uint32_t t0hCycles = cyclesForNs(400);        // 0.40 us
    const uint32_t t1hCycles = cyclesForNs(800);        // 0.80 us

    // 一帧仅 24 bit（约 30 us）。保存原中断状态，发送期间短暂关中断保证脉宽精确。
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (int bit = 23; bit >= 0; --bit) {
        const uint32_t start = DWT->CYCCNT;
        const uint32_t highCycles = ((grb >> bit) & 1U) ? t1hCycles : t0hCycles;
        pinHigh();
        while (static_cast<uint32_t>(DWT->CYCCNT - start) < highCycles) {
        }
        pinLow();
        while (static_cast<uint32_t>(DWT->CYCCNT - start) < bitPeriodCycles) {
        }
    }
    __set_PRIMASK(primask);

    // 帧后引脚保持低电平，任务下一次发送间隔远大于复位时间。
    return true;
}
