#pragma once
#include "chassis_controller.hpp"
#include "dvc_dji_motor.hpp"

namespace chassis_app {

class WheelBus {
public:
    bool init(FDCAN_HandleTypeDef* bus);
    Feedback feedback() const;
    bool transmit(const Output& out);

private:
    bool sendBoth(bool stopping);
    DjiMotor motors_[kWheelCount];
    FDCAN_HandleTypeDef* bus_ = nullptr;
};

} // namespace chassis_app
