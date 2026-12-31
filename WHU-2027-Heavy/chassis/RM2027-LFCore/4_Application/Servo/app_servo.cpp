#include "app_servo.h"
#include "dvc_servo.hpp"
#include "dvc_head_power.hpp"
#include "mechanism_control.hpp"
#include "tim.h"
#include "FreeRTOS.h"
#include "task.h"

namespace {
constexpr uint32_t kPeriodMs = 10;  // 把调试写入的脉宽复制到比较寄存器
constexpr uint32_t kStackWords = 256;

StaticTask_t task_tcb;
StackType_t task_stack[kStackWords];

void servoTask(void*)
{
    TickType_t lastWake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(kPeriodMs));
        servo.setPulseUs(g_servo_pulse_us);
        head_power.setEnabled(g_mechanism_status.head_power);
    }
}
} // namespace

extern "C" {
volatile uint32_t g_servo_pulse_us = SERVO_CENTER_PULSE_US;

void Servo_Init(void)
{
    MX_TIM1_Init();
    servo.init();
    servo.setPulseUs(g_servo_pulse_us);
    head_power.init();
    xTaskCreateStatic(servoTask, "Servo", kStackWords, nullptr,
                      tskIDLE_PRIORITY + 1, task_stack, &task_tcb);
}
} // extern "C"
