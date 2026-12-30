#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 调试期直接写入的舵机脉宽，单位 us，限制在 500~2500，默认 1500。 */
extern volatile uint32_t g_servo_pulse_us;

void Servo_Init(void);

#ifdef __cplusplus
}
#endif
