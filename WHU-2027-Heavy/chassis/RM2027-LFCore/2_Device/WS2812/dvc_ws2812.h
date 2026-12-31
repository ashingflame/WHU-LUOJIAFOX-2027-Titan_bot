#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 板载单颗 WS2812B-3528（LED3），数据脚 PA07（DIN）。
void ws2812_init(void);
bool ws2812_write_rgb(uint8_t r, uint8_t g, uint8_t b);

#ifdef __cplusplus
}
#endif
