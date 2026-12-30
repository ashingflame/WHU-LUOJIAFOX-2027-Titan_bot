#include "mechanism_bus.hpp"
#include "mechanism_config.hpp"

extern "C" {
chassis_app::ScanEntry g_mechanism_scan[11]{};
}

namespace chassis_app {
namespace {
void scan(FDCAN_HandleTypeDef* bus, const FDCAN_RxHeaderTypeDef* header,
          const uint8_t* bytes, uint8_t size)
{
    if (bus != bspFdcanGetHandle(kMechanismCan) || header->FDFormat != FDCAN_CLASSIC_CAN ||
        header->Identifier < 0x201 || header->Identifier > 0x20b || !bytes || size != 8) { return; }
    const uint16_t encoder = (bytes[0] << 8) | bytes[1];
    if (encoder >= kDjiEncoderRange) { return; }
    ScanEntry& entry = g_mechanism_scan[header->Identifier - 0x201];
    entry.encoder = encoder;
    entry.rpm = int16_t((bytes[2] << 8) | bytes[3]);
    entry.last_ms = HAL_GetTick();
    ++entry.frames;
}

bool registerAxis(DjiMotor& motor, FDCAN_HandleTypeDef* bus, MotorType type, AxisConfig axis)
{
    if (!motor.init(type, axis.id, bus, axis.sign, axis.reduction)) { return false; }
    motor.setOfflineTimeout(kFeedbackTimeoutMs);
    return MotorBase::registerMotor(motor);
}

AxisFeedback readAxis(const DjiMotor& motor)
{
    constexpr float toDeg = 180.0f / 3.14159265359f;
    AxisFeedback axis{};
    DjiMotorData data;
    {
        // 将同一帧的时间戳、计数与数据一起复制，浮点换算放在临界区外。
        MotorCriticalSection lock;
        const uint32_t now = HAL_GetTick();
        data = motor.data();
        axis.frames = motor.rxCount();
        axis.online = motor.isOnline(now);
        if (data.initialized) { axis.age_ms = now - motor.lastRxTick(); }
    }
    axis.encoder = data.encoder;
    axis.rpm = data.velocity_rpm * motor.direction();
    axis.current_raw = data.current_raw;
    axis.temperature = data.temperature;
    axis.error = data.error_code;
    axis.travel_deg = data.total_angle_rad * toDeg;
    axis.speed_dps = data.velocity_rad_s * toDeg;
    return axis;
}
} // namespace

bool MechanismBus::init(FDCAN_HandleTypeDef* bus)
{
    return registerAxis(feeder_, bus, MotorType::DjiM3508, kFeeder)
        && registerAxis(yaw_, bus, MotorType::DjiGm6020, kYawMotor)
        && registerAxis(pitch_, bus, MotorType::DjiGm6020, kPitchMotor)
        && bspFdcanAddObserver(scan);
}

MechanismFeedback MechanismBus::feedback() const
{
    return {readAxis(feeder_), readAxis(yaw_), readAxis(pitch_)};
}

bool MechanismBus::transmit(bool feed, int16_t current, bool stabilize, int16_t yawVoltage,
                            int16_t pitchVoltage)
{
    // Yaw 和 Pitch 共用一帧，先更新两个槽位再打包。未使能且无历史输出时保持静默。
    const uint8_t active = (feed ? 1U : 0U) | (stabilize ? 2U : 0U);
    pending_ |= active;
    if (!pending_) { return true; }
    feeder_.setCommand(feed ? current : 0);
    yaw_.setCommand(stabilize ? yawVoltage : 0);
    pitch_.setCommand(stabilize ? pitchVoltage : 0);
    auto* port = feeder_.bus();
    const uint32_t count = pending_ == 3 ? 2U : 1U;
    if (active && HAL_FDCAN_GetTxFifoFreeLevel(port) < count) { return false; }
    bool ok = true;
    if (pending_ & 1U) {
        ok = DjiMotor::sendGroup(port, feeder_.txIdentifier());
        if (ok && !feed) { pending_ &= ~1U; }
    }
    if ((pending_ & 2U) && (ok || !active)) {
        const bool sent = DjiMotor::sendGroup(port, yaw_.txIdentifier());
        if (sent && !stabilize) { pending_ &= ~2U; }
        ok = ok && sent;
    }
    return ok;
}

} // namespace chassis_app
