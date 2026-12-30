#pragma once
#include "board_link.hpp"
#include "gimbal_config.hpp"
#include "dvc_dji_motor.hpp"
#include "alg_pid.h"

namespace gimbal {
struct Command {
    heavy_link::MotorRequest request{};
    uint32_t tick = 0, count = 0, stops = 0, errors = 0;
    uint8_t sequence = 0;
    bool valid = false;
};

// CAN3 ISR only. Stops are counted so that a later request cannot hide a stop
// received in the same 2 ms interval.
class Inbox {
public:
    void receive(const uint8_t* bytes, uint8_t length, uint32_t now);
    Command latest{};
};

enum class State : uint8_t { Unconfigured, LinkLost, MotorFault, WaitStop, Stopped, Running, CanFault };

struct MotorStatus {
    State state = State::Unconfigured;
    uint8_t online = 0, temperature[3]{}, error[3]{};
    int32_t rpm[3]{};
    int16_t current[3]{}, reference[3]{};
    uint32_t failures = 0;
};

class Friction {
public:
    bool init(FDCAN_HandleTypeDef* bus, const Wheel (&wheels)[3] = kWheels);
    void step(const Command& command, bool healthy, uint32_t now);
    MotorStatus status{};
private:
    void stop(State reason);
    bool configured_ = false, ready_ = false, sent_ = false;
    uint32_t last_stop_ = 0, last_error_ = 0;
    FDCAN_HandleTypeDef* bus_ = nullptr;
    Wheel wheels_[3]{};
    DjiMotor motors_[3]{};
    PID pid_[3]{};
};
} // namespace gimbal
