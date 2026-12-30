#include "app_indicator.h"
#include "dvc_ws2812.h"
#include "FreeRTOS.h"
#include "task.h"

namespace {
constexpr uint32_t kPeriodMs = 40;     // 25 fps
constexpr float kHueStepDeg = 3.6f;    // 每拍 +3.6 度，约 4 秒流转完一圈彩虹
constexpr uint32_t kStackWords = 512;  // 2 KB 栈空间

StaticTask_t task_tcb;
StackType_t task_stack[kStackWords];

void hsvToRgb(float hueDeg, uint8_t& r, uint8_t& g, uint8_t& b)
{
    const float h = hueDeg / 60.0f;
    const int sector = static_cast<int>(h);
    const float f = h - static_cast<float>(sector);
    const float p = 0.0f;
    const float q = 1.0f - f;
    const float t = f;
    float rf = 0.0f, gf = 0.0f, bf = 0.0f;
    switch (sector % 6) {
        case 0: rf = 1.0f; gf = t;    bf = p; break;
        case 1: rf = q;    gf = 1.0f; bf = p; break;
        case 2: rf = p;    gf = 1.0f; bf = t; break;
        case 3: rf = p;    gf = q;    bf = 1.0f; break;
        case 4: rf = t;    gf = p;    bf = 1.0f; break;
        default: rf = 1.0f; gf = p;   bf = q; break;
    }
    r = static_cast<uint8_t>(rf * 255.0f + 0.5f);
    g = static_cast<uint8_t>(gf * 255.0f + 0.5f);
    b = static_cast<uint8_t>(bf * 255.0f + 0.5f);
}

void indicatorTask(void*)
{
    float hue = 0.0f;
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(kPeriodMs));
        uint8_t r = 0, g = 0, b = 0;
        hsvToRgb(hue, r, g, b);
        if (ws2812_write_rgb(r, g, b)) {
            ++g_indicator_status.frames;
            g_indicator_status.hue_deg = static_cast<uint32_t>(hue);
        }
        hue += kHueStepDeg;
        if (hue >= 360.0f) {
            hue -= 360.0f;
        }
    }
}
} // namespace

extern "C" {
IndicatorStatus g_indicator_status{};

void Indicator_Init(void)
{
    ws2812_init();
    xTaskCreateStatic(indicatorTask, "Indicator", kStackWords, nullptr,
                      tskIDLE_PRIORITY + 1, task_stack, &task_tcb);
}
} // extern "C"
