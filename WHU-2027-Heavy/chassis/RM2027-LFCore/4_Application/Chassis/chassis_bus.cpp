#include "chassis_bus.hpp"

namespace chassis_app {

static_assert(kMaxCurrentRaw <= DJI_M3508_MAX_COMMAND, "Current exceeds C620 range");

bool WheelBus::init(FDCAN_HandleTypeDef* bus)
{
    bus_ = bus;
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        const float reduction = i < 4 ? kMecanumReduction : kOmniReduction;
        if (!motors_[i].init(MotorType::DjiM3508, i + 1U, bus_, kForwardSign[i], reduction)) {
            return false;
        }
        motors_[i].setOfflineTimeout(kFeedbackTimeoutMs);
        if (!MotorBase::registerMotor(motors_[i])) { return false; }
    }
    return true;
}

Feedback WheelBus::feedback() const
{
    Feedback fb{};
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        MotorCriticalSection lock;
        const DjiMotorData data = motors_[i].data();
        fb.rpm[i] = data.velocity_rpm * motors_[i].direction();
        fb.temperature[i] = data.temperature;
        fb.error[i] = data.error_code;
        if (motors_[i].isOnline()) { fb.online |= 1U << i; }
    }
    return fb;
}

bool WheelBus::sendBoth(bool stopping)
{
    // 运行时前组失败就转入全组停车，停车时两个组都要尝试。ID 7、8 槽默认置零。
    const bool corners = DjiMotor::sendGroup(bus_, 0x200U);
    if (!corners && !stopping) { return false; }
    const bool middle = DjiMotor::sendGroup(bus_, 0x1FFU);
    return corners && middle;
}

bool WheelBus::transmit(const Output& out)
{
    // 本任务独占两帧。只有两个空槽均可用时才尝试非零指令。
    if (out.active && HAL_FDCAN_GetTxFifoFreeLevel(bus_) >= 2U) {
        for (uint8_t i = 0; i < kWheelCount; ++i) {
            motors_[i].setCommand(out.current[i]);
        }
        if (sendBoth(false)) { return true; }
    }
    // 失效立即清空缓存并尽力补发。总线故障时无法保证电调收到了零帧。
    for (auto& motor : motors_) { motor.setCommand(0); }
    const bool zeros = sendBoth(true);
    return !out.active && zeros;
}

} // namespace chassis_app
