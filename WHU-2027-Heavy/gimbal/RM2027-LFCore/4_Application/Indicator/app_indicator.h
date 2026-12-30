#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct IndicatorStatus {
    uint32_t frames;  // 已发送的彩虹帧数
    uint32_t hue_deg; // 当前色相（0~359）
} IndicatorStatus;

extern IndicatorStatus g_indicator_status;

void Indicator_Init(void);

#ifdef __cplusplus
}
#endif
