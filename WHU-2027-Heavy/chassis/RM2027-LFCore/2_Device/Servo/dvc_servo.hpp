#pragma once
#include <cstdint>

/* MC02 servo output: PE13 / TIM1_CH3, 50 Hz, 20 ms period, 500~2500 us pulse. */
constexpr uint32_t SERVO_PERIOD_US = 20000U;
constexpr uint32_t SERVO_MIN_PULSE_US = 500U;
constexpr uint32_t SERVO_MAX_PULSE_US = 2500U;
constexpr uint32_t SERVO_CENTER_PULSE_US = 1500U;

class Servo {
public:
    /** @brief Configure TIM1_CH3 compare and start PWM. Repeated calls are harmless. */
    bool init();

    /** @brief Set the pulse width in microseconds, clamped to 500~2500. */
    void setPulseUs(uint32_t pulse_us);

    uint32_t pulseUs() const { return pulse_us_; }
    bool isInitialized() const { return initialized_; }

private:
    uint32_t pulse_us_ = SERVO_CENTER_PULSE_US;
    bool initialized_ = false;
};

extern Servo servo;
