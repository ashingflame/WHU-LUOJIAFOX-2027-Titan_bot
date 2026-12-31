#include "dvc_head_power.hpp"

#include "tim.h"

HeadPower head_power;

bool HeadPower::init()
{
    if (initialized_) {
        return true;
    }

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        return false;
    }
    initialized_ = true;
    setEnabled(enabled_);
    return true;
}

void HeadPower::setEnabled(bool on)
{
    enabled_ = on;
    if (!initialized_) {
        return;
    }
    const uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, on ? period : 0U);
}
