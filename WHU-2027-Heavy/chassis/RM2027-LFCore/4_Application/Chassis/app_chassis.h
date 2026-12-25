#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void Chassis_Init(void);
void Chassis_Control(void);
void Control_Task(void const *argument);
void WheelDebug_Task(void const *argument);

// USB CDC callbacks. No HAL transmit or wheel control in the receive interrupt.
void WheelDebug_Receive(const uint8_t *data, uint32_t length);
void WheelDebug_Disconnect(void);

#ifdef __cplusplus
}
#endif
