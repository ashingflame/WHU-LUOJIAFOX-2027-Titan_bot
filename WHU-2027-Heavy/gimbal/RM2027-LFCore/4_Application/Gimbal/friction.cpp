#include "friction.hpp"
#include <algorithm>

namespace gimbal {
using namespace heavy_link;
namespace {
void resetLoop(PID& loop)
{
    loop.init();
    loop.init(kKp, kKi, 0, 0, kIntegralLimit, kCurrentLimit, 0.002f);
}
}

void Inbox::receive(const uint8_t* bytes, uint8_t length, uint32_t now)
{
    if (!bytes || length != 8 || (bytes[0] != 0xb0 && bytes[0] != 0xb1)) {
        latest.valid = false;
        latest.request = {};
        ++latest.errors;
        return;
    }
    const bool enable = bytes[0] == 0xb1;
    const uint8_t delta = uint8_t(bytes[1] - latest.sequence);
    const bool expired = now - latest.tick >= kRequestExpiry;
    if (latest.count && (delta == 0 || (delta >= 128 && !expired))) {
        // A stale request cannot renew its own watchdog. A stop always wins.
        if (!enable) { latest.valid = false; latest.request = {}; ++latest.errors; }
        return;
    }
    // A resumed stream must not conceal a timeout between two control ticks.
    if (enable && expired && latest.count) { ++latest.errors; }
    latest.tick = now;
    latest.sequence = bytes[1];
    latest.request = {};
    ++latest.count;
    latest.valid = true;
    if (!enable) { ++latest.stops; return; }
    latest.request.enable = true;
    for (unsigned i = 0; i < 3; ++i) { latest.request.rpm[i] = get16(bytes + 2*i + 2); }
}

bool Friction::init(FDCAN_HandleTypeDef* bus, const Wheel (&wheels)[3])
{
    bus_ = bus;
    configured_ = true;
    for (unsigned i = 0; i < 3; ++i) {
        const Wheel w = wheels[i];
        if (w.id < 1 || w.id > 4) { return false; }
        for (unsigned j = 0; j < i; ++j) { if (wheels[j].id == w.id) { return false; } }
        wheels_[i] = w;
        configured_ &= (w.direction == 1 || w.direction == -1) && w.max_rpm && w.max_rpm <= 32767;
        // With unknown installation signs keep reporting raw feedback, inhibit all outputs.
        auto& motor = motors_[i];
        if (!motor.init(MotorType::DjiM3508, w.id, bus, w.direction < 0 ? -1 : 1)) { return false; }
        motor.setOfflineTimeout(kFeedbackTimeoutMs);
        if (!MotorBase::registerMotor(motor)) { return false; }
    }
    stop(configured_ ? State::WaitStop : State::Unconfigured);
    return true;
}

void Friction::stop(State reason)
{
    if (status.state == State::Running || reason == State::CanFault) { sent_ = true; }
    status.state = reason;
    for (unsigned i = 0; i < 3; ++i) {
        status.current[i] = status.reference[i] = 0;
        motors_[i].setCommand(0);
        resetLoop(pid_[i]);
    }
    if (sent_) {
        sent_ = !DjiMotor::sendGroup(bus_, 0x200);
        if (sent_) { ++status.failures; ready_ = false; status.state = State::CanFault; }
    }
}

void Friction::step(const Command& command, bool healthy, uint32_t now)
{
    status.online = 0;
    bool good = true;
    for (unsigned i = 0; i < 3; ++i) {
        auto& motor = motors_[i];
        MotorCriticalSection lock;
        const auto data = motor.data();
        if (motor.isOnline(HAL_GetTick())) { status.online |= uint8_t(1U << i); }
        status.rpm[i] = int32_t(data.velocity_rpm) * motor.direction();
        status.temperature[i] = data.temperature;
        status.error[i] = data.error_code;
        good &= !data.error_code && data.temperature < kTemperatureLimit;
    }
    const bool stopped = command.stops != last_stop_;
    const bool interrupted = command.errors != last_error_;
    last_error_ = command.errors;
    last_stop_ = command.stops;
    if (!configured_) { stop(State::Unconfigured); return; }
    if (!healthy || !command.valid || interrupted || now - command.tick >= kRequestExpiry) {
        ready_ = false;
        stop(healthy ? State::LinkLost : State::CanFault);
        return;
    }
    if (!good || status.online != 7) {
        ready_ = false;
        stop(State::MotorFault);
        return;
    }
    if (stopped || !command.request.enable) {
        if (stopped) { ready_ = true; }
        stop(ready_ ? State::Stopped : State::WaitStop);
        return;
    }
    for (unsigned i = 0; i < 3; ++i) {
        if (command.request.rpm[i] > wheels_[i].max_rpm ||
            std::abs(status.rpm[i]) > wheels_[i].max_rpm) { ready_ = false; }
    }
    if (!ready_) { stop(State::WaitStop); return; }
    status.state = State::Running;
    for (unsigned i = 0; i < 3; ++i) {
        const int target = command.request.rpm[i];
        if (target == 0) {
            status.reference[i] = status.current[i] = 0;
            resetLoop(pid_[i]);
        } else {
            const int diff = target - status.reference[i];
            status.reference[i] += std::max(-kRampRpm, std::min(diff, kRampRpm));
            pid_[i].setTarget(status.reference[i]);
            pid_[i].setNow(float(status.rpm[i]));
            pid_[i].timCalculatePeriodElapsedCallback();
            status.current[i] = int16_t(pid_[i].getOut());
        }
        motors_[i].setCommand(status.current[i]);
    }
    if (!DjiMotor::sendGroup(bus_, 0x200)) {
        ++status.failures;
        ready_ = false;
        stop(State::CanFault);
    }
}
} // namespace gimbal
