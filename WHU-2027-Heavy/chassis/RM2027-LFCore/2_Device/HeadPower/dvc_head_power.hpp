#pragma once
#include <cstdint>

/* 云台板 5V 供电使能：PE9 / TIM1_CH1，沿用 50 Hz 时基。
   CCR = 0 为 0 V，CCR = ARR + 1 为恒定高电平（100% 占空比）。 */
class HeadPower {
public:
    /** @brief 先清零比较值再启动 PWM，避免上电毛刺。重复调用无副作用。 */
    bool init();

    /** @brief 使能/撤销 5V 输出。未 init 时只记录状态。 */
    void setEnabled(bool on);

    bool enabled() const { return enabled_; }
    bool isInitialized() const { return initialized_; }

private:
    bool initialized_ = false;
    bool enabled_ = false;
};

extern HeadPower head_power;
