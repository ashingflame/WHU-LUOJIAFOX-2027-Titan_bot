#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void Gimbal_Init(void);
void Shoot_Task(void const* argument);
void MiniPC_Task(void const* argument);
void BoardLink_Task(void const* argument);
void Gimbal_Receive(const uint8_t* bytes, uint32_t size);
void Gimbal_Disconnect(void);
#ifdef __cplusplus
}
#endif
