#include "wheel_debug.hpp"
#include <string.h>

namespace chassis_app {
namespace {

void skipSpaces(const char*& p)
{
    while (*p == ' ') { ++p; }
}

// 仅接受有界十进制整数，避免 scanf 的动态内存、溢出与部分匹配。
bool readNumber(const char*& p, int limit, int16_t& result)
{
    if (*p != ' ') { return false; }
    skipSpaces(p);
    const bool negative = *p == '-';
    if (negative || *p == '+') { ++p; }
    if (*p < '0' || *p > '9') { return false; }
    int n = 0;
    while (*p >= '0' && *p <= '9') {
        n = n * 10 + (*p++ - '0');
        if (n > limit) { return false; }
    }
    result = static_cast<int16_t>(negative ? -n : n);
    return true;
}

State parse(const char* p, Request& request)
{
    skipSpaces(p);
    if (strcmp(p, "STOP") == 0) { return State::Stop; }
    if (*p == 'W') {
        ++p;
        int16_t id;
        if (!readNumber(p, kWheelCount, id) || id < 1 ||
            !readNumber(p, kMaxDebugRpm, request.rpm[id - 1])) {
            return State::Invalid;
        }
        request.active = 1U << (id - 1);
    } else if (*p == 'V') {
        ++p;
        request.mix = true;
        request.active = kAllWheels;
        if (!readNumber(p, kMaxDebugRpm, request.forward) ||
            !readNumber(p, kMaxDebugRpm, request.left) ||
            !readNumber(p, kMaxDebugRpm, request.yaw)) { return State::Invalid; }
    } else if (strncmp(p, "ALL", 3) == 0) {
        request.active = kAllWheels;
        p += 3;
        for (auto& rpm : request.rpm) {
            if (!readNumber(p, kMaxDebugRpm, rpm)) { return State::Invalid; }
        }
    } else {
        return State::Invalid;
    }
    skipSpaces(p);
    return *p == 0 ? State::Running : State::Invalid;
}

} // namespace

void DebugInput::publish(Request request, uint32_t now)
{
    request.sequence = request_.sequence + 1U;
    request.received_ms = now;
    request_ = request;
}

void DebugInput::disconnect(uint32_t now)
{
    used_ = 0;
    discard_ = false;
    Request request{};
    request.action = State::Stop;
    publishUsb(request, now);
}

void DebugInput::receive(const uint8_t* data, uint32_t size, uint32_t now)
{
    // 超时半包、超长行、非打印字符均丢弃到下一个行结束符。
    for (uint32_t i = 0; i < size; ++i) {
        const uint8_t c = data[i];
        const bool end = c == '\r' || c == '\n';
        if (!discard_ && ((used_ && now - last_byte_ms_ > 250U) ||
            (!end && (c < 32 || c > 126 || used_ >= sizeof(line_) - 1U)))) {
            Request invalid{};
            invalid.action = State::Invalid;
            publishUsb(invalid, now);
            used_ = 0;
            discard_ = true;
        }
        last_byte_ms_ = now;
        if (end) {
            if (used_) {
                line_[used_] = 0;
                Request request{};
                request.action = parse(line_, request);
                publishUsb(request, now);
            }
            discard_ = false;
            used_ = 0;
        } else if (!discard_) {
            line_[used_++] = static_cast<char>(c);
        }
    }
}

const char* stateName(State state)
{
    switch (state) {
    case State::Idle:       return "IDLE";
    case State::Running:    return "RUN";
    case State::Stop:       return "STOP";
    case State::Timeout:    return "TIMEOUT";
    case State::Invalid:    return "INVALID";
    case State::Offline:    return "OFFLINE";
    case State::MotorFault: return "MOTOR_FAULT";
    case State::CanFault:   return "CAN_FAULT";
    }
    return "UNKNOWN";
}

void DebugInput::publishUsb(Request request, uint32_t now)
{
    if (probe_mode_ != 0) {
        if (request.action == State::Running) { return; }
        // USB 停车、断开或坏包优先，丢弃同一拍尚未处理的 SWD 提交。
        probe_seq_ = g_wheel_cmd.seq;
    }
    publish(request, now);
}

Request DebugInput::latest(uint32_t now)
{
    const uint32_t mode = g_wheel_cmd.mode;
    const uint32_t seq = g_wheel_cmd.seq;
    Request cmd{};
    if (mode != probe_mode_) {
        // 换入口时撤销旧请求和 USB 半包。保留的参数与序号不能触发运动。
        used_ = 0;
        discard_ = false;
        probe_mode_ = mode;
        cmd.action = (mode <= kProbeFollow || isTimedWheelTest(mode)) ? State::Stop : State::Invalid;
    } else if (!mode || seq == probe_seq_) {
        return request_;
    } else if (!seq) {
        cmd.action = State::Stop;
    } else {
        const auto valid = [](int32_t v) { return v >= -kMaxDebugRpm && v <= kMaxDebugRpm; };
        cmd.action = State::Invalid;
        if (isTimedWheelTest(mode)) {
            // 只接受一次明确的 0 -> 1，忽略之前点动留下的速度和轮号。
            if (probe_seq_ == 0 && seq == 1) { cmd.action = State::Running; }
        } else if (mode == 1) {
            const uint32_t id = g_wheel_cmd.id;
            const int32_t rpm = g_wheel_cmd.rpm;
            if (id >= 1 && id <= kWheelCount && valid(rpm)) {
                cmd.action = State::Running;
                cmd.active = 1U << (id - 1);
                cmd.rpm[id - 1] = static_cast<int16_t>(rpm);
            }
        } else if (mode == 2 || mode == kProbeFollow) {
            const int32_t f = g_wheel_cmd.forward, l = g_wheel_cmd.left, y = g_wheel_cmd.yaw;
            if (valid(f) && valid(l) && (mode == kProbeFollow || valid(y))) {
                cmd.action = State::Running;
                cmd.active = kAllWheels;
                cmd.mix = true;
                cmd.forward = static_cast<int16_t>(f);
                cmd.left = static_cast<int16_t>(l);
                cmd.yaw = mode == kProbeFollow ? 0 : static_cast<int16_t>(y);
            }
        }
        if (mode != g_wheel_cmd.mode || seq != g_wheel_cmd.seq) { cmd.action = State::Invalid; }
    }
    probe_seq_ = seq;
    publish(cmd, now);
    return request_;
}

} // namespace chassis_app

extern "C" {
volatile chassis_app::ProbeCommand g_wheel_cmd{chassis_app::kRadioFollow, 0, 0, 0, 0, 0, 0};
}
