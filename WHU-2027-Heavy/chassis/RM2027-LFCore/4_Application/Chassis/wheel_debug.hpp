#pragma once
#include "chassis_input.hpp"

namespace chassis_app {

// USB 中断和控制任务共用一个请求。控制任务在临界区内读取并处理 SWD 提交。
class DebugInput {
public:
    void receive(const uint8_t* data, uint32_t size, uint32_t now);
    void disconnect(uint32_t now);
    Request latest(uint32_t now);
    uint32_t mode() const { return probe_mode_; }

private:
    void publish(Request request, uint32_t now);
    void publishUsb(Request request, uint32_t now);
    uint32_t probe_mode_ = kRadioFollow, probe_seq_ = 0;
    char line_[64] = {};
    uint8_t used_ = 0;
    bool discard_ = false;
    uint32_t last_byte_ms_ = 0;
    Request request_{};
};

// EmberProbe 运行时只写自然对齐的 32 位标量。先填参数，最后改变 seq。
struct ProbeCommand {
    uint32_t mode; // 0 USB，1 单轮，2 混控，3 遥控跟随，4 探针跟随。架空测试 5、6 默认禁用。
    uint32_t id;
    int32_t rpm;
    int32_t forward, left, yaw;
    uint32_t seq;  // 不同的非零值提交一次，写 0 停车
};

struct WheelStatus {
    uint32_t tick_ms;
    uint32_t sequence;
    uint8_t can;
    Feedback feedback;
    Output output;
    uint32_t rx_lost;
    uint32_t tx_failed;
    bool bus_off;
    FollowStatus follow;
    TrajectoryStatus trajectory;
};

const char* stateName(State state);

} // namespace chassis_app

extern "C" chassis_app::WheelStatus g_wheel_status;
extern "C" volatile chassis_app::ProbeCommand g_wheel_cmd;
