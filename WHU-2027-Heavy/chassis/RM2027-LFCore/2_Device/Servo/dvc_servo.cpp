#include "dvc_servo.hpp"

#include "tim.h"

namespace {
constexpr uint32_t SERVO_TIMER_TICK_HZ = 1000000U;

uint32_t timerClock()
{
    uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
    if ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE2) != RCC_APB2_DIV1) {
        pclk2 *= 2U;
    }
    return pclk2;
}
} // namespace

Servo servo;

bool Servo::init()
{
    if (initialized_) {
        return true;
    }

    const uint32_t prescaler = timerClock() / SERVO_TIMER_TICK_HZ;
    if (prescaler == 0U) {
        return false;
    }

    __HAL_TIM_SET_PRESCALER(&htim1, prescaler - 1U);
    __HAL_TIM_SET_AUTORELOAD(&htim1, SERVO_PERIOD_US - 1U);
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) {
        return false;
    }

    initialized_ = true;
    setPulseUs(pulse_us_);
    return true;
}

void Servo::setPulseUs(uint32_t pulse_us)
{
    if (pulse_us < SERVO_MIN_PULSE_US) {
        pulse_us = SERVO_MIN_PULSE_US;
    } else if (pulse_us > SERVO_MAX_PULSE_US) {
        pulse_us = SERVO_MAX_PULSE_US;
    }
    pulse_us_ = pulse_us;
    if (initialized_) {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, pulse_us_);
    }
}
