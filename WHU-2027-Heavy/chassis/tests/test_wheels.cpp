// PC test. Only the MCU, RTOS and CAN FIFO are simulated.
#include "app_chassis.h"
#include "chassis_follow.hpp"
#include "usart.h"
#include "arm_forward.hpp"
#include "arm_link.hpp"
#include "yaw_link.h"
#include "imu_link.h"
#include "gimbal_link.hpp"
#include "mechanism_control.hpp"
#include "wheel_debug.hpp"
#include "dvc_dji_motor.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <initializer_list>

using namespace chassis_app;
static FDCAN_HandleTypeDef ports[] = {{1}, {2}, {3}};
static auto* expected = &ports[kWheelCan - 1];
static auto* linkPort = &ports[kYawCan - 1];
static auto* mechanismPort = &ports[kMechanismCan - 1];
static BspFdcanObserver observers[2]{};
static unsigned observerCount = 0;
static BspFdcanStats mechanismStats{};
static int16_t mechanismSent[8]{};
static uint32_t mechanismFrames[2]{}, mechanismFail = 0, mechanismSpace = 4;
static BspFdcanStats linkStats{};
static heavy_link::Frame boardRequest{};
static BspFdcanStats stats{};
static uint32_t now = 0, space = 4, failId = 0;
static int initMask = 0, frames = 0;
static int16_t sent[8]{};

void Error_Handler() { std::abort(); }
void MX_FDCAN1_Init() { initMask |= 1; }
void MX_FDCAN2_Init() { initMask |= 2; }
void MX_FDCAN3_Init() { initMask |= 4; }
uint32_t HAL_GetTick() { return now; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef* bus)
{
    return kMechanismsEnabled && bus == mechanismPort ? mechanismSpace : space;
}
FDCAN_HandleTypeDef* bspFdcanGetHandle(uint8_t index) { return &ports[index - 1]; }
void bspFdcanInitBus(FDCAN_HandleTypeDef* bus)
{
    assert(bus == expected || bus == linkPort || (kMechanismsEnabled && bus == mechanismPort));
}
bool bspFdcanAddObserver(BspFdcanObserver callback)
{
    assert(observerCount < 2);
    observers[observerCount++] = callback;
    return true;
}
bool bspFdcanGetStats(FDCAN_HandleTypeDef* bus, BspFdcanStats* out)
{
    if (kMechanismsEnabled && bus == mechanismPort) { *out = mechanismStats; return true; }
    assert(bus == expected || bus == linkPort);
    *out = bus == expected ? stats : linkStats;
    return true;
}
bool bspFdcanSend(FDCAN_HandleTypeDef* bus, uint32_t id, const uint8_t* bytes, uint8_t len)
{
    if (bus == linkPort) {
        assert(kYawCan == 3 && !kCan2MonitorOnly && id == heavy_link::kMotorRequest && len == 8);
        boardRequest.id = id;
        memcpy(boardRequest.bytes, bytes, 8);
        return !linkStats.bus_off;
    }
    if (kMechanismsEnabled && bus == mechanismPort) {
        assert(len == 8 && (id == 0x200 || id == 0x1ff));
        if (!mechanismSpace || id == mechanismFail) {
            ++mechanismStats.tx_failed;
            mechanismFail = 0;
            return false;
        }
        const int group = id == 0x200 ? 0 : 1;
        ++mechanismFrames[group];
        for (int i = 0; i < 4; ++i) {
            mechanismSent[4 * group + i] = int16_t((bytes[2*i] << 8) | bytes[2*i+1]);
        }
        return true;
    }
    assert(bus == expected && len == 8);
    assert(id == 0x1FFu || id == 0x200u);
    ++frames;
    if (id == failId) {
        ++stats.tx_failed;
        failId = 0;
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        sent[(id == 0x200 ? 0 : 4) + i] = int16_t((bytes[2*i] << 8) | bytes[2*i+1]);
    }
    assert(!sent[6] && !sent[7]);
    return true;
}

static void feedback(int id, int raw = 0, uint8_t temperature = 30, uint8_t error = 0)
{
    uint8_t bytes[8] = {0, 5, uint8_t(uint16_t(raw) >> 8), uint8_t(raw), 0, 0, temperature, error};
    ++stats.rx_frames;
    bspFdcanRxHandler(expected, 0x200 + id, bytes, 8);
}

static void receive(const char* line)
{
    WheelDebug_Receive(reinterpret_cast<const uint8_t*>(line), uint32_t(std::strlen(line)));
}

static void run(int cycles = 1, uint8_t online = 0x3F)
{
    while (cycles--) {
        for (int i = 0; i < 6; ++i) { if (online & (1 << i)) feedback(i + 1); }
        Chassis_Control();
        now += 2;
    }
}

static void stopped(State state)
{
    if (g_wheel_status.output.state != state) {
        std::fprintf(stderr, "t=%u expected %s got %s\n", unsigned(now), stateName(state),
                     stateName(g_wheel_status.output.state));
        std::abort();
    }
    assert(g_wheel_status.output.active == 0);
    for (int value : g_wheel_status.output.current) assert(value == 0);
    for (int value : sent) assert(value == 0);
}

static void checkTargets(const char* command, int a, int b, int c, int d, int e, int f)
{
    receive(command);
    run(220);
    const int goals[] = {a,b,c,d,e,f};
    assert(g_wheel_status.output.active == 0x3F);
    for (int i = 0; i < 6; ++i) {
        assert(g_wheel_status.output.target[i] == goals[i]);
        assert(std::abs(int(sent[i])) <= kMaxCurrentRaw);
    }
}

static void testFollowLink();
static void testTrajectory();
static void testRadioStartup();
static void testArmForward(const char* path);
static void testGimbalLink();
static void testMechanisms(const char* scenario);

int main(int argc, char** argv)
{
    Chassis_Init();
    assert(initMask == ((1 << (kWheelCan - 1)) | (1 << (kYawCan - 1))
                       | (kMechanismsEnabled ? 1 << (kMechanismCan - 1) : 0)));
    assert(linkPort != expected && observerCount == (kMechanismsEnabled ? 2 : 1));
    assert(g_wheel_cmd.mode == kRadioFollow);
    assert(MotorBase::motorCount() == (kMechanismsEnabled ? 9 : 6));
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        const float reduction = i < 4 ? 3591.0f / 187.0f : 268.0f / 17.0f;
        assert(MotorBase::motorAt(i)->reductionRatio() == reduction);
    }
    now += 15; // UART DMA starts before the scheduler. No command has arrived yet.
    Chassis_Control();
    stopped(State::Idle);
    assert(!g_wheel_status.follow.armed && !g_wheel_status.follow.active);
    if (kYawCan == 3 && !kCan2MonitorOnly) {
        assert(boardRequest.id == heavy_link::kMotorRequest && boardRequest.bytes[0] == 0xb0);
        for (unsigned i = 2; i < 8; ++i) { assert(boardRequest.bytes[i] == 0); }
    }
    if (argc > 1) {
        if (std::strcmp(argv[1], "--arm") == 0) {
            testArmForward(argc > 2 ? argv[2] : nullptr);
            return 0;
        }
        if (std::strcmp(argv[1], "--gimbal") == 0) {
            testGimbalLink();
            return 0;
        }
        if (std::strcmp(argv[1], "--mechanisms") == 0) {
            testMechanisms(argc > 2 ? argv[2] : "");
            return 0;
        }
        assert(argc == 2 && std::strcmp(argv[1], "--vt13") == 0);
        testRadioStartup();
        return 0;
    }
    g_wheel_cmd.mode = 0;
    Chassis_Control();
    stopped(State::Stop);
    uint8_t bad[8]{};
    bspFdcanRxHandler(&ports[kWheelCan % 3], 0x205, bad, 8);
    bspFdcanRxHandler(expected, 0x205, bad, 7);
    Chassis_Control();
    assert(g_wheel_status.feedback.online == 0);
    receive("W 5 300\n");
    run(1, 0);
    stopped(State::Offline);
    run(1, 16);
    stopped(State::Offline);
    receive("W 5 ");
    run(1, 16);
    stopped(State::Offline);
    receive("300\r\n");
    run(1,16);
    assert(g_wheel_status.output.active == 16 && frames == 6);
    assert(sent[4] == int(10 * (15000 + 10 + 1500) * kHeroMpsPerRpm) * kForwardSign[4]);
    for (int i = 0; i < 8; ++i) if (i != 4) assert(sent[i] == 0);
    run(5,0);
    assert(g_wheel_status.output.active == 16); // 10 ms is still online
    run(1,0);
    stopped(State::Offline);
    run();
    stopped(State::Offline);
    std::puts("PASS registration, bus isolation, ID5, split command, timeout and no replay");

    checkTargets("V 300 0 0\n",300,300,300,300,255,255);
    assert(sent[0]<0 && sent[1]>0 && sent[2]>0 && sent[3]<0);
    // Check raw CAN signs independently of the configured direction table.
    assert(sent[4] > 0 && sent[5] < 0);  // Right ID 5, left ID 6.
    // Inject rotor feedback, then check the actual DjiMotor output-shaft conversion.
    constexpr int16_t forwardRawRpm[] = {-300, 300, 300, -300, 255, -255};
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        feedback(i + 1, forwardRawRpm[i]);
        auto* motor = static_cast<DjiMotor*>(MotorBase::motorAt(i));
        const double speedMmS = motor->data().velocity_rad_s * (i < 4 ? 78.88 : 76.2);
        assert(std::abs(speedMmS - 129.05) < 0.05);
    }
    Chassis_Control();
    for (int i = 0; i < 6; ++i) assert(g_wheel_status.feedback.rpm[i] == (i < 4 ? 300 : 255));
    checkTargets("V -300 0 0\n",-300,-300,-300,-300,-255,-255);
    assert(sent[4] < 0 && sent[5] > 0);
    std::puts("PASS XROLL 17/268, stock M3508, 300/255 rotor RPM and matching rim speeds");
    receive("STOP\n");
    run();
    stopped(State::Stop);
    checkTargets("V 0 300 0\n",300,-300,300,-300,0,0);
    assert(sent[0]<0 && sent[1]<0 && sent[2]>0 && sent[3]>0);
    feedback(5, 60);
    feedback(6, -60);
    Chassis_Control();
    assert(sent[4] < 0 && sent[5] > 0);  // 0 RPM actively rejects disturbance
    receive("STOP\n");
    run();
    receive("V 0 0 400\n");
    run();
    assert(g_wheel_status.output.target[0] == kMaxStepRpm);
    const int firstOmniStep = int(kMaxStepRpm*kOmniYawRatio + 0.5f);
    assert(g_wheel_status.output.target[4] == firstOmniStep);   // Right advances on positive yaw.
    assert(g_wheel_status.output.target[5] == -firstOmniStep);  // Left reverses.
    // Independent expectations from the measured wheel geometry, not the firmware ratio.
    checkTargets("V 0 0 400\n",400,-400,-400,400,165,-165);
    for (int i = 0; i < 4; ++i) assert(sent[i] < 0);
    assert(sent[4] > 0 && sent[5] > 0);  // CCW: right forward, left backward.
    checkTargets("V 0 0 -1000\n",-1000,1000,1000,-1000,-412,412);
    checkTargets("V 200 50 -100\n",150,250,350,50,129,211);
    checkTargets("V 800 800 0\n",1600,0,1600,0,680,680);
    checkTargets("V 2000 2000 0\n",2000,0,2000,0,850,850);
    assert(std::abs(int(sent[0])) == kMaxCurrentRaw);
    run(6,31);
    stopped(State::Offline);
    run();
    stopped(State::Offline);
    std::puts("PASS forward/reverse, strafe with active hold, spin, superposition, limits and group stop");

    checkTargets("ALL 300 300 300 300 300 300\n",300,300,300,300,300,300);
    receive("ALL 100 -200 300 -400 -500 600\n");
    run(70);
    for (int i = 0; i < 6; ++i) {
        assert(sent[i] == g_wheel_status.output.current[i] * kForwardSign[i]);
        assert(sent[i] != 0);
    }
    receive("W 6 200\n");
    run();
    assert(sent[5] && g_wheel_status.output.active == 32);
    for (int i = 0; i < 5; ++i) assert(sent[i] == 0);
    WheelDebug_Disconnect();
    run();
    stopped(State::Stop);
    receive("W 6 -2000\n");
    run(200);
    assert(g_wheel_status.output.active == 32 && g_wheel_status.output.target[5] == -2000);
    receive("STOP\n");
    run();
    checkTargets("ALL 2000 -2000 0 0 2000 -2000\n",2000,-2000,0,0,2000,-2000);
    const char* invalid[] = {"W 0 0\n","W 7 50\n","W 6 2001\n","W 1 100x\n",
                             "V 0 -2001 0\n","ALL 0 0 0 0 0 2001\n",
                             "V 1 2\n","ALL 1 2 3 4 5\n","W 2 -99999999\n","V 1 2 3 4\n"};
    for (auto line : invalid) {
        receive(line);
        run();
        stopped(State::Invalid);
    }
    receive("W 1 ");
    now += 300;
    receive("200\n");
    run();
    stopped(State::Invalid);
    now = 0xFFFFFF00u;
    receive("V 100 0 0\n");
    run(kPulseMs / 2);
    assert(g_wheel_status.output.active == 63);
    run();
    stopped(State::Timeout);
    std::puts("PASS dual command frames, slots 7/8, USB loss, bad packets and tick wrap");

    receive("W 6 200\n");
    feedback(6,0,kStopTemperatureC);
    Chassis_Control();
    stopped(State::MotorFault);
    receive("V 0 100 0\n");
    feedback(5,0,30,1);
    Chassis_Control();
    stopped(State::MotorFault);
    for (auto id : {0x200,0x1FF}) {
        int start = frames;
        receive("V 300 0 0\n");
        failId = id;
        run();
        assert(frames - start == (id == 0x200 ? 3 : 4));
        stopped(State::CanFault);
        run();
        stopped(State::CanFault);
    }
    space = 1;
    receive("V 100 0 0\n");
    run();
    stopped(State::CanFault);
    space = 4;
    stats.bus_off = true;
    receive("W 1 300\n");
    run();
    stopped(State::CanFault);
    stats.bus_off = false;
    run();
    stopped(State::CanFault);
    std::printf("PASS motor errors, TX failures, bus-off and no replay (CAN%u)\n", unsigned(kWheelCan));

    // Emulate individual 32-bit writes from EmberProbe. No USB command is needed.
    auto& cmd = g_wheel_cmd;
    cmd.id = 5;
    cmd.rpm = 200;
    cmd.seq = 10;
    cmd.mode = 1;
    run();
    stopped(State::Stop); // mode change consumes any existing sequence
    cmd.seq = 11;
    run(20, 16);
    assert(g_wheel_status.output.active == 16 && g_wheel_status.output.target[4] == 200);
    for (int i = 0; i < 8; ++i) assert((sent[i] != 0) == (i == 4));
    cmd.rpm = -200;
    cmd.seq = 11;
    run(kPulseMs / kPeriodMs - 20, 16);
    assert(g_wheel_status.output.target[4] == 200);
    run(2, 16);
    stopped(State::Timeout);
    cmd.seq = 12;
    run(20);
    assert(g_wheel_status.output.target[4] == -200);
    cmd.seq = 0;
    run();
    stopped(State::Stop);
    cmd.id = 7;
    cmd.seq = 13;
    run();
    stopped(State::Invalid);
    cmd.id = 0;
    cmd.seq = 14;
    run();
    stopped(State::Invalid);
    cmd.id = 6;
    cmd.rpm = INT32_MIN;
    cmd.seq = 15;
    run();
    stopped(State::Invalid);
    cmd.rpm = 200;
    run();
    stopped(State::Invalid);
    std::puts("PASS DAP single wheel, staged edits, signed RPM, limits, one-shot and stop");

    for (int sign : {1, -1}) {
        cmd.rpm = sign * 2000;
        ++cmd.seq;
        for (int step = 1; step <= 200; ++step) {
            run();
            assert(g_wheel_status.output.active == 32);
            assert(g_wheel_status.output.target[5] == sign * step * 10);
            assert(std::abs(int(sent[5])) <= 3000);
        }
        run(300);
        assert(g_wheel_status.output.target[5] == sign * 2000);
        run();
        stopped(State::Timeout);
        cmd.rpm = sign * 2001;
        ++cmd.seq;
        run();
        stopped(State::Invalid);
    }
    std::puts("PASS USB and DAP +/-2000 RPM, 400 ms ramp, current limit, 1 s timeout and +/-2001 rejection");

    cmd.mode = 2;
    run();
    stopped(State::Stop);
    cmd.forward = cmd.left = 2000;
    cmd.yaw = 0;
    ++cmd.seq;
    run(220);
    const int capped[] = {2000, 0, 2000, 0, 850, 850};
    for (int i = 0; i < 6; ++i) assert(g_wheel_status.output.target[i] == capped[i]);
    cmd.forward = 2001;
    ++cmd.seq;
    run();
    stopped(State::Invalid);
    cmd.forward = 300;
    cmd.left = cmd.yaw = 0;
    cmd.seq = 16;
    run(30);
    for (int i = 0; i < 6; ++i) assert(g_wheel_status.output.target[i] == (i < 4 ? 300 : 255));
    cmd.forward = 200;
    cmd.left = 50;
    cmd.yaw = -100;
    cmd.seq = 17;
    run(40);
    const int mixed[] = {150,250,350,50,129,211};
    for (int i = 0; i < 6; ++i) assert(g_wheel_status.output.target[i] == mixed[i]);
    run(6, 31);
    stopped(State::Offline);
    run();
    stopped(State::Offline);
    cmd.yaw = 65536;
    cmd.seq = 18;
    run();
    stopped(State::Invalid);
    cmd.yaw = 0;
    cmd.seq = 19;
    run();
    assert(g_wheel_status.output.active == 63);
    stats.bus_off = true;
    run();
    stats.bus_off = false;
    run();
    stopped(State::CanFault);
    std::puts("PASS DAP mixing, full-width validation, feedback loss, bus-off and no replay");

    cmd.seq = 20;
    run();
    receive("W 2 300\n");
    run();
    assert(g_wheel_status.output.active == 63);
    cmd.seq = 21;
    receive("STOP\n");
    run(2);
    stopped(State::Stop);
    cmd.seq = 22;
    run();
    WheelDebug_Disconnect();
    run();
    stopped(State::Stop);
    cmd.mode = 9;
    run();
    stopped(State::Invalid);
    receive("W 2 ");
    cmd.mode = 0;
    run();
    stopped(State::Stop);
    receive("300\n");
    run();
    stopped(State::Invalid);
    receive("W 2 300\n");
    run();
    assert(g_wheel_status.output.active == 2);
    cmd.mode = 1;
    run(2);
    stopped(State::Stop);
    std::puts("PASS USB backup, STOP priority, disconnect, invalid mode and handover");

    FollowController follow;
    assert(wrapYawDeg(180) == -180 && wrapYawDeg(-180) == -180);
    assert(wrapYawDeg(359) == -1 && wrapYawDeg(-359) == 1);
    assert(follow.update(0, 0, 2.999f).wz_rad_s == 0);
    assert(follow.update(0, 0, -2.999f).wz_rad_s == 0);
    const BodyVelocity edge = follow.update(4, -4, 3);
    assert(edge.vx_mps == 3 && edge.vy_mps == -3);
    assert(std::fabs(edge.wz_rad_s - 0.903f) < 1e-5f);
    assert(std::fabs(follow.update(0, 0, 3).wz_rad_s - 0.606f) < 1e-5f);
    for (int i = 0; i < 100; ++i) { follow.update(0, 0, 3); }
    assert(std::fabs(follow.update(0, 0, 3).wz_rad_s - 0.65f) < 1e-5f);
    follow.reset();
    assert(std::fabs(follow.update(0, 0, -3).wz_rad_s + 0.903f) < 1e-5f);
    assert(follow.update(0, 0, 179).wz_rad_s == 5);
    assert(follow.update(0, 0, 181).wz_rad_s == -5);
    std::puts("PASS Hero yaw sign, wrapping, deadband boundary, discrete PID, reset and limits");

    // Ideal kinematic round trip with independent dimensions and rotor ratios.
    Feedback ideal{};
    const BodyVelocity combined{0.1f, -0.05f, 0.25f};
    FollowController::wheelTargets(combined, kMaxRcRpm, ideal.rpm);
    const double omni = 3.141592653589793 * 0.1524 * 17 / (60 * 268);
    assert(ideal.rpm[4] == std::lround((0.1 + 0.1915 * 0.25) / omni));
    assert(ideal.rpm[5] == std::lround((0.1 - 0.1915 * 0.25) / omni));
    const BodyVelocity measured = estimateVelocity(ideal);
    assert(std::fabs(measured.vx_mps - 0.1f) < 0.00025f);
    assert(std::fabs(measured.vy_mps + 0.05f) < 0.00025f);
    assert(std::fabs(measured.wz_rad_s - 0.25f) < 0.0006f);
    std::puts("PASS Heavy SI units, six-wheel inverse kinematics and body velocity estimate");
    testFollowLink();
    testTrajectory();
}

static void linkFrame(uint32_t id, const uint8_t* payload, uint8_t len = 8,
                      FDCAN_HandleTypeDef* port = linkPort, uint32_t format = FDCAN_CLASSIC_CAN)
{
    FDCAN_RxHeaderTypeDef hdr{id, format};
    bspFdcanRxHandler(port, id, payload, len);
    for (unsigned i = 0; i < observerCount; ++i) { observers[i](port, &hdr, payload, len); }
}

static DMA_HandleTypeDef dma{};
UART_HandleTypeDef huart7{&dma};
UART_HandleTypeDef huart10{};
static bool txReady;
static int txResult = HAL_OK;
static const uint8_t* txBytes;
static unsigned keyTxCount;
static uint8_t lastKeyFrame[arm_keys::kFrameSize];
static uint8_t* uartBytes;
static uint16_t capacity;
static bool dmaReady, uartReady;
void MX_DMA_Init() { dmaReady = true; }
void MX_USART10_UART_Init() { assert(dmaReady); txReady = true; }
int HAL_UART_Transmit_DMA(UART_HandleTypeDef* port, const uint8_t* data, uint16_t size)
{
    assert(txReady && port == &huart10 && uint64_t(data) % 32 == 0);
    assert(size == 39 || size == arm_keys::kFrameSize);
    if (size == arm_keys::kFrameSize) {
        // The key frame is independent of the six-axis relay. Validate it and
        // complete it immediately so existing relay tests can keep running.
        if (txResult != HAL_OK) return txResult;
        assert(data[0] == 0xa5 && data[1] == arm_keys::kFramePayloadLength);
        assert(data[5] == arm_keys::kFrameCommandLow && data[6] == arm_keys::kFrameCommandHigh);
        assert(verify_CRC8_check_sum(const_cast<uint8_t*>(data), 5));
        assert(verify_CRC16_check_sum(const_cast<uint8_t*>(data), size));
        std::memcpy(lastKeyFrame, data, size);
        ++keyTxCount;
        HAL_UART_TxCpltCallback(&huart10);
        return HAL_OK;
    }
    if (txResult == HAL_OK) txBytes = data;
    return txResult;
}
void MX_UART7_Init() { assert(dmaReady); uartReady = true; }
int HAL_UART_Receive_DMA(UART_HandleTypeDef* port, uint8_t* data, uint16_t size)
{
    assert(uartReady && port == &huart7 && uint64_t(data) % 32 == 0);
    uartBytes = data;
    dma.remaining = capacity = size;
    return HAL_OK;
}
int HAL_UART_AbortReceive(UART_HandleTypeDef* port)
{
    assert(port == &huart7);
    return HAL_OK;
}

static void serial(uint8_t byte)
{
    uartBytes[capacity - dma.remaining] = byte;
    if (--dma.remaining == 0) { dma.remaining = capacity; }
}

// Independent bit packing and bitwise CRC for the Hero 21-byte VT13 frame.
static void radio(int mode, int x = 0, int y = 0, int keys = 0, bool bad = false,
                  unsigned splitCycles = 0, int wheel = 0, int ch0 = 0, int ch1 = 0, int trigger = 0)
{
    uint8_t bytes[21] = {0xa9, 0x53};
    const uint64_t fields = uint64_t(1024 + ch0) | (uint64_t(1024 + ch1) << 11) | (uint64_t(1024 + x) << 22)
                          | (uint64_t(1024 + y) << 33) | (uint64_t(mode) << 44)
                          | (uint64_t(1024 + wheel) << 49) | (uint64_t(trigger ? 1U : 0U) << 60);
    for (int i = 0; i < 8; ++i) { bytes[2+i] = uint8_t(fields >> (8*i)); }
    bytes[17] = uint8_t(keys);
    bytes[18] = uint8_t(keys >> 8);
    uint16_t crc = 0xffff;
    for (int i = 0; i < 19; ++i) {
        crc ^= bytes[i];
        for (int j = 0; j < 8; ++j) { crc = (crc >> 1) ^ ((crc & 1) ? 0x8408 : 0); }
    }
    bytes[19] = uint8_t(crc) ^ bad;
    bytes[20] = uint8_t(crc >> 8);
    for (int i = 0; i < 21; ++i) {
        serial(bytes[i]);
        if (i == 7 && splitCycles) { run(splitCycles); }
    }
}

static uint16_t serialNo = 65533;
static void yawFrame(int cdeg = 0, bool valid = true)
{
    uint8_t data[8]{};
    heavy_yaw_pack(data, cdeg, ++serialNo, valid);
    linkFrame(HEAVY_YAW_CAN_ID, data);
}

// VT13 期望轮速以 1000 RPM 为基数，按当前 kMaxRcRpm 上限换算。
static int rcRpm(int rpm)
{
    return int(std::lround(rpm * (double(kMaxRcRpm) / 1000.0)));
}

static void enableFollow(int mode = 1)
{
    radio(0);
    run();
    stopped(State::Stop);
    assert(g_wheel_status.follow.armed);
    radio(mode);
    yawFrame();
    run();
    assert(g_wheel_status.output.active == kAllWheels && g_wheel_status.follow.active);
}

static void testGimbalLink()
{
    using namespace heavy_link;
    uint8_t data[24]{}, end[8]{kPcOnline, 3, 24};
    heavy_write_f32le(data, 1.25f);
    heavy_write_f32le(data+12, -0.25f);
    put16(end+6, pcChecksum(data, end));
    for (int i = 0; i < 3; ++i) { linkFrame(kPcData+i, data+8*i); }
    linkFrame(kPcEnd, end);
    run();
    const auto& pc = g_gimbal_link.pc;
    assert(pc.valid && pc.data.mode == 3 && pc.sequence == 24);
    assert(pc.data.yaw == 1.25f && pc.data.pitch == -0.25f);
    assert(!g_wheel_status.follow.active && !g_wheel_status.follow.yaw_frames);
    const MotorRequest request{{10,20,30},true};
    requestGimbalWheels(request);
    run(5);
    assert(boardRequest.bytes[0] == 0xb0);
    enableFollow();
    requestGimbalWheels(request);
    run(5);
    assert(boardRequest.bytes[0] == 0xb1 && get16(boardRequest.bytes+2) == 10 &&
           get16(boardRequest.bytes+4) == 20 && get16(boardRequest.bytes+6) == 30);
    radio(0);
    run();
    assert(boardRequest.bytes[0] == 0xb0);
    run(51);
    assert(!pc.valid && pc.data.mode == 0 && !g_gimbal_link.last_request.enable);
    std::puts("PASS CAN3 PC telemetry isolation, independent speed request and radio stop");
}

// Fresh MCU process. Only UART DMA, yaw CAN and motor feedback feed the task.
// No writes to g_wheel_cmd, no USB commands.
static void testMechanisms(const char* scenario)
{
    const auto& s = g_mechanism_status;
    auto& cmd = g_mechanism_cmd;
    if (!kMechanismsEnabled) {
        cmd.gimbal_enable = cmd.feeder_seq = 1;
        run(10);
        assert(s.can == 0 && !mechanismFrames[0] && !mechanismFrames[1]);
        std::puts("PASS occupied CAN2: no mechanism registration, transmission or remapping");
        return;
    }
    assert(s.can == 2 && mechanismPort != expected && mechanismPort != linkPort);
    const auto motor = [](unsigned id, int encoder, int rpm = 0, int temp = 30, int error = 0) {
        const uint8_t data[] = {uint8_t(encoder >> 8), uint8_t(encoder), uint8_t(uint16_t(rpm) >> 8),
                                uint8_t(rpm), 0, 123, uint8_t(temp), uint8_t(error)};
        linkFrame(id, data, 8, mechanismPort);
    };
    const unsigned fId = 0x200 + kFeeder.id, yId = 0x204 + kYawMotor.id, pId = 0x204 + kPitchMotor.id;
    const int f = kFeeder.id - 1, y = 3 + kYawMotor.id, p = 3 + kPitchMotor.id;
    const auto step = [&](int yaw = 8190, int pitch = 80, int feeder = 8190) {
        if (yaw >= 0) { motor(yId, yaw); }
        if (pitch >= 0) { motor(pId, pitch); }
        if (feeder >= 0) { motor(fId, feeder); }
        run();
        for (int i = 0; i < 8; ++i) {
            if (i != f && i != y && i != p) { assert(mechanismSent[i] == 0); }
            assert(std::abs(int(mechanismSent[i])) <= (i == f ? DJI_M3508_MAX_COMMAND : kGimbalVoltageLimit));
        }
    };
    const auto imu = [](float yaw, float pitch, float rateY = 0, float rateP = 0) {
        uint8_t angle[8], rate[8], pit[8];
        heavy_imu_pack(angle, rate, pit, yaw, rateY, pitch, rateP);
        linkFrame(HEAVY_YAW_ANGLE_ID, angle);
        linkFrame(HEAVY_YAW_RATE_ID, rate);
        linkFrame(HEAVY_PITCH_IMU_ID, pit);
    };
    if (kCan2MonitorOnly) {
        step();
        assert(!cmd.gimbal_enable && !s.boot_hold_pending && s.feedback.pitch.online);
        cmd.gimbal_enable = cmd.feeder_seq = 1;
        cmd.feeder_cdeg = 100;
        imu(45, 10);
        step(1, 70);
        assert(s.imu.valid && g_mechanism_scan[pId - 0x201].encoder == 70);
        assert(s.mode == GimbalMode::Off && !mechanismFrames[0] && !mechanismFrames[1]);
        std::puts("PASS CAN2 monitor: scan enabled, no group frames even with command writes");
        return;
    }
    assert(s.boot_hold_pending && !cmd.feeder_seq && cmd.gimbal_enable == 1);
    if (std::strcmp(scenario, "feeder") == 0) {
        // Drive the production CAN decoder with an independent, multi-turn encoder trace.
        // M3508 P19: half an output turn = round(8192 * 3591 / 187 / 2) ticks.
        constexpr int halfTurn = 78656;
        int counts = 8170;
        auto sample = [&](int delta = 0, int rpm = 0) {
            counts += delta;
            motor(fId, counts & 8191, rpm);
            step(-1, -1, -1);
            assert(std::fabs(s.feeder_target_rpm) <= 200 && std::abs(int(mechanismSent[f])) <= DJI_M3508_MAX_COMMAND);
        };
        sample();
        assert(cmd.feeder_cdeg == 18000 && cmd.feeder_seq == 0 && !mechanismFrames[0]);
        cmd.feeder_seq = 1;
        sample();
        assert(s.feeder_state == State::Running && s.feeder_target_deg == 180 && mechanismSent[f] > 0);
        assert(s.feeder_pid.position.kp == 8 && s.feeder_pid.position.ki == 0 && s.feeder_pid.position.kd == 4);
        assert(s.feeder_pid.speed.kp == 25 && s.feeder_pid.speed.ki == 0 && s.feeder_pid.speed.kd == 3);
        g_feeder_pid.position.kp = 6;
        g_feeder_pid.speed.kp = 20;
        cmd.feeder_cdeg = -18000;
        for (int direction : {1, -1}) {
            if (direction < 0) {
                cmd.feeder_seq = 0;
                sample();
                cmd.feeder_seq = 1;
                sample();
                assert(std::fabs(s.feeder_target_deg) < 0.02f && mechanismSent[f] < 0);
                assert(s.feeder_pid.position.kp == 6 && s.feeder_pid.speed.kp == 20);
            }
            // 48 counts per 2 ms corresponds to about 176 rotor RPM, including nine full wraps.
            for (int left = halfTurn; left > 0; left -= 48) {
                sample(direction * (left > 48 ? 48 : left), direction * 176);
                assert(s.feeder_state == State::Running && !s.feeder_done);
            }
            assert(s.feeder_elapsed_ms > 3000 && std::fabs(s.feeder_error_deg) < 0.02f);
            assert(std::fabs((s.feedback.feeder.travel_deg - s.feeder_start_deg) / 4 - direction * 45) < 0.01f);
            if (direction > 0) { assert(s.feeder_pid.position.kp == 8 && s.feeder_pid.speed.kp == 25); }
            for (unsigned i = 0; i < kFeederSettleMs / kPeriodMs; ++i) { sample(); }
            assert(s.feeder_done && s.feeder_state == State::Stop && !mechanismSent[f]);
            const auto framesAtStop = mechanismFrames[0];
            sample();
            assert(s.feeder_done && mechanismFrames[0] == framesAtStop);
        }
        std::puts("PASS feeder: +/-180 output deg = +/-45 disc deg, multi-wrap, settle and no replay");
        std::puts("PASS Hero PID baseline and staged EmberProbe changes applied on next step only");

        const auto submit = [&](int32_t cdeg) {
            cmd.feeder_seq = 0;
            sample();
            cmd.feeder_cdeg = cdeg;
            cmd.feeder_seq = 1;
            sample();
        };
        for (int32_t invalid : {0, -18001, 18001, INT32_MIN}) {
            submit(invalid);
            assert(s.feeder_state == State::Invalid && !mechanismSent[f]);
        }
        for (float invalid : {NAN, INFINITY, -1.0f, 1.01f}) {
            g_feeder_pid.speed.ki = invalid;
            submit(18000);
            assert(s.feeder_state == State::Invalid && !mechanismSent[f]);
        }
        g_feeder_pid.speed.ki = 0;
        submit(18000);
        for (unsigned i = 0; i < kFeederProgressMs / kPeriodMs; ++i) { sample(); }
        assert(s.feeder_state == State::MotorFault && !s.feeder_done && !mechanismSent[f]);
        sample();
        assert(s.feeder_state == State::MotorFault);
        submit(18000);
        for (unsigned i = 0; i < kFeederTimeoutMs / kPeriodMs; ++i) { sample(4, 15); }
        assert(s.feeder_state == State::Timeout && !s.feeder_done && !mechanismSent[f]);
        submit(18000);
        for (int i = 0; i < 6; ++i) { step(-1, -1, -1); }
        assert(s.feeder_state == State::Offline && !mechanismSent[f]);
        sample();
        assert(s.feeder_state == State::Offline);
        submit(18000);
        receive("STOP\n");
        sample();
        assert(s.feeder_state == State::Stop && !s.feeder_done && !mechanismSent[f]);
        std::puts("PASS feeder: command/PID validation, stall, hard timeout, feedback loss and USB STOP");
        return;
    }
    if (std::strcmp(scenario, "slot") == 0) {
        // 扳机逐格定位：每格 180° 输出轴，到位停留 100 ms 后自动下一格；关闭后走完当前格并保持。
        cmd.gimbal_enable = 0;
        enableFollow();
        int counts = 2000;
        const auto tick = [&](int delta, int rpm, int trigger = 0) {
            counts += delta;
            motor(fId, counts & 8191, rpm);
            radio(1, 0, 0, 0, false, 0, 0, 0, 0, trigger);
            step(-1, -1, -1);
        };
        tick(0, 0);
        assert(s.feedback.feeder.online && s.feeder_state == State::Stop && !s.feeder_trigger_on);
        const float base = s.feedback.feeder.travel_deg;
        constexpr int slotCounts = 78656; // 180° 输出轴对应的编码器增量
        tick(0, 0, 1);
        assert(s.feeder_trigger_on && s.feeder_trigger_count == 1);
        tick(0, 0, 1);
        assert(s.feeder_state == State::Running);
        assert(std::fabs(s.feeder_target_deg - (base + 180.0f)) < 0.01f);
        for (int left = slotCounts; left > 0; left -= 300) { tick(left > 300 ? 300 : left, 2000, 1); }
        // 贴住目标后静摩擦抖动 ±20 rpm 不应拖到超时。
        for (unsigned i = 0; i < (kFeederSettleMs + 20) / kPeriodMs; ++i) {
            tick(0, (i & 1U) ? 20 : -20, 1);
        }
        assert(s.feeder_slot_count == 1 && s.feeder_state == State::Running);
        assert(std::fabs(s.feedback.feeder.travel_deg - (base + 180.0f)) < 0.5f);
        for (unsigned i = 0; i < (kFeederSlotPauseMs + 20) / kPeriodMs; ++i) { tick(0, 0, 1); }
        assert(std::fabs(s.feeder_target_deg - (base + 360.0f)) < 0.01f);
        // 关闭扳机：当前格走完才停，之后保持当前目标位置。
        tick(0, 0, 0);
        tick(0, 0, 1);
        tick(0, 0, 1);
        assert(!s.feeder_trigger_on && s.feeder_state == State::Running);
        for (int left = slotCounts; left > 0; left -= 300) { tick(left > 300 ? 300 : left, 2000, 0); }
        for (unsigned i = 0; i < (kFeederSettleMs + 20) / kPeriodMs; ++i) { tick(0, 0, 0); }
        assert(s.feeder_slot_count == 2 && s.feeder_holding && s.feeder_state == State::Running);
        assert(std::fabs(s.feeder_target_deg - (base + 360.0f)) < 0.01f);
        // 重新打开：从保持位置继续下一格。
        tick(0, 0, 0);
        tick(0, 0, 1);
        tick(0, 0, 1);
        assert(s.feeder_trigger_on && std::fabs(s.feeder_target_deg - (base + 540.0f)) < 0.01f);
        // 转不动但电流顶满：宽限 200 ms 后再持续 300 ms 判堵转并关掉扳机。
        for (unsigned i = 0; i < (kFeederStallGraceMs + kFeederStallMs + 40) / kPeriodMs; ++i) {
            tick(0, 0, 1);
        }
        tick(0, 0, 1);
        assert(s.feeder_stall_count == 1 && s.feeder_stalled);
        assert(!s.feeder_trigger_on && s.feeder_state == State::MotorFault && !mechanismSent[f]);
        tick(0, 0, 1);
        // 停机后 Trigger 计数已清零，但终态不能被 Stop 覆盖。
        assert(s.feeder_state == State::MotorFault && !mechanismSent[f]);
        std::puts("PASS VT13 trigger: slot indexing, pause, hold on stop and stall guard");
        return;
    }
    if (std::strcmp(scenario, "follow") == 0) {
        // 云台未进入 IMU 闭环时底盘转向由 VT13 拨轮直接给角速度；进入 IMU 后用 yaw 编码器
        // 相对角做跟随 PID；板间 0x301 相对角有效时优先于两者。
        const auto tick = [&](int yawEnc, int dial, bool imuOn) {
            if (imuOn) { imu(0, 0); }
            radio(1, 0, 0, 0, false, 0, dial);
            step(yawEnc, 80, 8190);
        };
        radio(0);
        step();
        assert(g_wheel_status.follow.armed);
        assert(g_dial_yaw_rate == 1.0f);
        // 0 档那拍机构输出被撤销；等遥控回到使能态后显式 0→1 才重新使能。
        tick(8190, 0, false);
        assert(g_wheel_status.follow.active);
        cmd.gimbal_enable = 0;
        tick(8190, 0, false);
        cmd.gimbal_enable = 1;
        tick(8190, 0, false);
        assert(s.mode == GimbalMode::EncoderHold);
        assert(s.yaw_relative_deg == 0 && g_wheel_status.follow.command.wz_rad_s == 0);
        tick(8190, 660, false); // 拨轮正拨 → 车体顺时针（角速度为负）
        assert(std::fabs(g_wheel_status.follow.command.wz_rad_s + g_dial_yaw_rate) < 1e-4f);
        tick(8190, -660, false); // 反向
        assert(std::fabs(g_wheel_status.follow.command.wz_rad_s - g_dial_yaw_rate) < 1e-4f);
        tick(8190, 300, false); // 死区内不转
        assert(g_wheel_status.follow.command.wz_rad_s == 0);
        // 拨轮比例可调：改 g_dial_yaw_rate 立即生效。
        g_dial_yaw_rate = 1.5f;
        tick(8190, 660, false);
        assert(std::fabs(g_wheel_status.follow.command.wz_rad_s + 1.5f) < 1e-4f);
        g_dial_yaw_rate = 1.0f;
        // 云台进入 IMU 闭环：拨轮失效，改用 yaw 编码器相对角。
        imu(0, 0);
        step();
        assert(s.mode == GimbalMode::Imu && g_wheel_status.follow.active);
        tick(8190, 660, true);
        assert(std::fabs(s.yaw_relative_deg) < 0.01f);
        assert(std::fabs(g_wheel_status.follow.command.wz_rad_s) < 1e-4f);
        // yaw 相对机械零点 +10°：PID 输出正角速度，底盘逆时针追赶。
        const int yawTen = (8190 + int(10 * 8192 / 360)) & 8191;
        tick(yawTen, 660, true); // 拨轮被忽略
        assert(std::fabs(s.yaw_relative_deg - 10.0f) < 0.1f);
        tick(yawTen, 660, true);
        tick(yawTen, 660, true);
        assert(g_wheel_status.follow.command.wz_rad_s > 1.9f &&
               g_wheel_status.follow.command.wz_rad_s < 2.1f);
        // 0x301 相对角到达后优先于编码器与拨轮。
        yawFrame(0);
        tick(yawTen, 660, true);
        yawFrame(0);
        step(yawTen, 80, 8190);
        assert(g_wheel_status.follow.command.wz_rad_s == 0);
        std::puts("PASS yaw source: dial without IMU, encoder follow with IMU, 0x301 priority");
        return;
    }
    if (std::strcmp(scenario, "headpower") == 0) {
        // 云台板 5V 供电：无姿态帧断电，收到姿态帧上电，断流超过 hold 时间断电，可强制覆盖。
        cmd.gimbal_enable = 0;   // 去掉上电锁位那一拍的 IMU 丢弃
        step();
        assert(!s.head_power);
        imu(10, 5);
        step();
        assert(s.head_power);
        for (unsigned i = 0; i < (kHeadPowerHoldMs - 4 * kPeriodMs) / kPeriodMs; ++i) { step(-1); }
        assert(s.head_power);   // 仍在保持窗口内
        for (unsigned i = 0; i < 8; ++i) { step(-1); }
        assert(!s.head_power);  // 超过保持时间断电
        g_head_power_force = 1;
        step(-1);
        assert(s.head_power);
        g_head_power_force = 0;
        imu(10, 5);
        step();
        assert(!s.head_power);
        g_head_power_force = -1;
        step();
        assert(s.head_power && s.feedback.yaw.online);
        std::puts("PASS head power follows gimbal attitude frames with hold and force override");
        return;
    }
    if (std::strcmp(scenario, "early-imu") == 0) {
        // Pitch arrives late. Use the simultaneous pair, not Yaw's first sample.
        for (unsigned i = 0; i < 60; ++i) {
            imu(-30, 5);
            step(510, -1, -1);
            assert(s.imu.valid && s.boot_hold_pending && !mechanismFrames[0] && !mechanismFrames[1]);
            assert(s.mode == GimbalMode::Off);
        }
        // Neither an old full group nor a pre-lock partial group can take over.
        uint8_t angle[8], rate[8], pitch[8];
        heavy_imu_pack(angle, rate, pitch, 75, 0, -5, 0);
        linkFrame(HEAVY_YAW_ANGLE_ID, angle);
        linkFrame(HEAVY_YAW_RATE_ID, rate);
        step(530, 80, -1);
        assert(s.mode == GimbalMode::EncoderHold && !s.imu.valid && !s.boot_hold_pending);
        const float held = s.yaw.target_deg;
        assert(held == s.feedback.yaw.travel_deg && held > 0.85f && !mechanismSent[y]);
        linkFrame(HEAVY_PITCH_IMU_ID, pitch);
        step(533, 79, -1);
        assert(s.mode == GimbalMode::EncoderHold && held == s.yaw.target_deg);
        assert(mechanismSent[y] < 0 && mechanismSent[p] > 0);
        // Let the orphan pitch frame expire before a new complete sample.
        for (unsigned i = 0; i <= kImuPairMs / kPeriodMs; ++i) { step(533, 79, -1); }
        imu(-110, 15);
        step(533, 79, -1);
        assert(s.mode == GimbalMode::Imu && s.yaw.target_deg == -110 && s.pitch.target_deg == 15);
        assert(!mechanismSent[y] && !mechanismSent[p] && !mechanismFrames[0]);
        std::puts("PASS staggered GM6020 boot: capture both positions, wait for fresh IMU, no feeder");
        return;
    }
    if (std::strcmp(scenario, "cancel") == 0) {
        step(-1, 80, -1);
        receive("STOP\n");
        step();
        step();
        assert(!s.boot_hold_pending);
        assert(!mechanismFrames[0] && !mechanismFrames[1] && s.mode == GimbalMode::Off);
        cmd.gimbal_enable = 0;
        step();
        cmd.gimbal_enable = 1;
        step();
        assert(s.mode == GimbalMode::EncoderHold);
        radio(0);
        step();
        assert(s.mode == GimbalMode::Off && !mechanismSent[y] && !mechanismSent[p]);
        std::puts("PASS STOP cancels pending boot hold, only explicit rearm can restart");
        return;
    }
    if (std::strcmp(scenario, "fault") == 0) {
        motor(yId, 123, 0, kStopTemperatureC);
        step(-1, 80, -1);
        assert(s.gimbal_state == State::MotorFault && !s.boot_hold_pending);
        imu(10, 20);
        step();
        assert(s.mode == GimbalMode::Off && !mechanismFrames[1]);
        assert(!mechanismFrames[0] && cmd.feeder_seq == 0);
        std::puts("PASS startup motor fault cancels automatic lock even after feedback recovers");
        return;
    }
    const unsigned unusedId = (yId != 0x205 && pId != 0x205) ? 0x205 :
                              (yId != 0x206 && pId != 0x206) ? 0x206 : 0x207;
    motor(unusedId, 512);
    motor(pId, 8192);
    run();
    assert(!s.feedback.pitch.online && g_mechanism_scan[unusedId - 0x201].encoder == 512);
    assert(!s.feedback.yaw.online && g_wheel_status.feedback.online == 0x3f);
    assert(!mechanismFrames[0] && !mechanismFrames[1] && s.mode == GimbalMode::Off);
    step();
    assert(s.feedback.feeder.online && s.feedback.yaw.online && s.feedback.pitch.online);
    assert(s.feedback.yaw.encoder == 8190 && s.feedback.pitch.encoder == 80);
    assert(s.feedback.feeder.current_raw == 123 && g_mechanism_scan[yId - 0x201].frames == 1);
    assert(!mechanismFrames[0] && mechanismFrames[1] == 1 && !cmd.feeder_seq);
    assert(!mechanismSent[y] && !mechanismSent[p] && cmd.gimbal_enable == 1);
    std::puts("PASS CAN2 scan and nine motors: separate CAN1 feedback, wait for valid encoders");

    assert(s.mode == GimbalMode::EncoderHold && s.yaw.target_deg == 0 && s.pitch.target_deg == 0);
    step(2, 76);
    assert(s.feedback.yaw.travel_deg > 0.17f && s.feedback.yaw.travel_deg < 0.18f);
    assert(mechanismSent[y] < 0 && mechanismSent[p] > 0 && mechanismFrames[1] == 2);
    step(3, 75);
    assert(s.yaw.target_deg == 0 && s.pitch.target_deg == 0 && !mechanismFrames[0]);
    std::puts("PASS startup without IMU: both encoders held, wrap handled, single 0x1ff per tick");

    const uint8_t angle[] = {11,22,33,44,0,0,0x34,0x43}; // 180 deg in the second float
    const uint8_t rate[] = {0,0,0,0,5,6,7,8};
    const uint8_t pit[] = {0,0,0x20,0xc1,0,0,0,0}; // -10 deg
    linkFrame(0x02, angle);
    linkFrame(0x04, rate);
    linkFrame(0x302, pit, 8, mechanismPort);
    linkFrame(0x302, pit, 8, linkPort, 1);
    step();
    assert(!s.imu.valid);
    linkFrame(0x302, pit);
    step();
    assert(s.imu.valid && s.imu.yaw_deg == 180 && s.imu.pitch_deg == -10);
    assert(s.mode == GimbalMode::Imu && s.yaw.error_deg == 0 && s.pitch.error_deg == 0);
    assert(g_wheel_status.follow.yaw_age_ms == UINT32_MAX);
    imu(-179.9f, -10.1f);
    step();
    assert(s.yaw.error_deg < 0 && s.yaw.error_deg > -0.11f && s.pitch.error_deg > 0);
    assert(mechanismSent[y] < 0 && mechanismSent[p] > 0);
    imu(180, -10, 0.1f, -0.1f);
    step();
    assert(mechanismSent[y] < 0 && mechanismSent[p] > 0);
    std::puts("PASS Hero 0x02/04 + pitch 0x302: little endian, IMU gyro damping and shortest yaw");

    for (unsigned ms = 2; ms < kImuTimeoutMs; ms += 2) {
        linkFrame(0x02, angle);
        step();
        assert(s.mode == GimbalMode::Imu);
    }
    step(8, 70);
    assert(s.mode == GimbalMode::EncoderHold && s.imu.age_ms == kImuTimeoutMs);
    const float lockYaw = s.yaw.target_deg, lockPitch = s.pitch.target_deg;
    assert(lockYaw > 0 && lockPitch < 0 && !mechanismSent[y] && !mechanismSent[p]);
    step(10, 69);
    assert(s.yaw.target_deg == lockYaw && s.pitch.target_deg == lockPitch);
    assert(mechanismSent[y] < 0 && mechanismSent[p] > 0);
    imu(767.0f, 25);
    step();
    assert(s.mode == GimbalMode::Imu && !mechanismSent[y] && !mechanismSent[p]);
    imu(NAN, 25);
    step();
    assert(s.mode == GimbalMode::EncoderHold && s.imu.errors);
    linkFrame(0x02, angle);
    for (unsigned i = 0; i < 6; ++i) { step(); }
    linkFrame(0x04, rate);
    linkFrame(0x302, pit);
    step();
    assert(!s.imu.valid);
    imu(0, 0);
    step();
    linkStats.bus_off = true;
    step();
    assert(s.mode == GimbalMode::EncoderHold);
    linkStats.bus_off = false;
    step();
    assert(s.mode == GimbalMode::EncoderHold);
    std::puts("PASS stale or incomplete IMU, NaN, CAN3 outage: fixed lock and bumpless angle recovery");

    cmd.feeder_cdeg = 100;
    cmd.feeder_seq = 1;
    step();
    assert(s.feeder_state == State::Running && s.feeder_target_rpm > 0 && mechanismSent[f] > 0);
    assert(s.feeder_target_deg == 1.0f);
    cmd.feeder_cdeg = -100;
    step(8190,80,435);
    assert(s.feeder_target_deg == 1.0f && std::fabs(s.feeder_target_rpm) < 50);
    motor(fId, 435, 120);
    step(8190,80,-1);
    assert(mechanismSent[f] < 0 && s.mode == GimbalMode::EncoderHold);
    for (unsigned ms = kPeriodMs; ms < kFeederSettleMs; ms += kPeriodMs) { step(8190,80,435); }
    assert(s.feeder_state == State::Running);
    step(8190,80,435);
    assert(s.feeder_state == State::Stop && s.feeder_done && mechanismSent[f] == 0);
    step();
    assert(s.feeder_state == State::Stop && s.feeder_done);
    cmd.feeder_seq = 0;
    step();
    cmd.feeder_cdeg = INT32_MIN;
    cmd.feeder_seq = 1;
    step();
    assert(s.feeder_state == State::Invalid && !mechanismSent[f]);
    std::puts("PASS M3508 relative angle -> rotor RPM -> current, feedback, settling and no replay");

    for (unsigned i = 0; i < 6; ++i) { step(-1); }
    assert(s.gimbal_state == State::Offline && !mechanismSent[y] && !mechanismSent[p]);
    step();
    assert(s.mode == GimbalMode::Off);
    cmd.gimbal_enable = cmd.feeder_seq = 0;
    step();
    cmd.gimbal_enable = 1;
    cmd.feeder_cdeg = -100;
    cmd.feeder_seq = 1;
    step();
    assert(mechanismSent[f] < 0);
    motor(fId, 8190, 0, 30, 4);
    step(8190,80,-1);
    assert(s.feeder_state == State::MotorFault && s.mode == GimbalMode::EncoderHold);
    motor(pId, 80, 0, 70);
    step(8190,-1);
    assert(s.gimbal_state == State::MotorFault);
    cmd.gimbal_enable = 0;
    step();
    cmd.gimbal_enable = 1;
    step();
    // 使能后云台相对使能位置转过超过 kGimbalTravelLimitDeg（GM6020 一圈 8192）。
    step((8190 + int(kGimbalTravelLimitDeg * 8192.0f / 360.0f) + 100) & 8191);
    assert(s.gimbal_state == State::MotorFault && !mechanismSent[y] && !mechanismSent[p]);
    std::puts("PASS feedback timeout, overheat, C620 error and travel limit require explicit reset");

    cmd.gimbal_enable = cmd.feeder_seq = 0;
    step();
    cmd.gimbal_enable = cmd.feeder_seq = 1;
    step();
    mechanismFail = 0x1ff;
    step(4,78);
    assert(s.gimbal_state == State::CanFault && s.feeder_state == State::CanFault);
    for (const auto raw : mechanismSent) { assert(!raw); }
    cmd.gimbal_enable = cmd.feeder_seq = 0;
    step();
    cmd.gimbal_enable = 1;
    step();
    mechanismSpace = 0;
    step(2);
    assert(s.stop_pending && s.mode == GimbalMode::Off);
    mechanismSpace = 4;
    step();
    assert(!s.stop_pending && !mechanismSent[y] && !mechanismSent[p]);
    cmd.gimbal_enable = 0;
    step();
    cmd.gimbal_enable = 1;
    step();
    mechanismStats.bus_off = true;
    step();
    assert(s.gimbal_state == State::CanFault && s.mode == GimbalMode::Off);
    mechanismStats.bus_off = false;
    step();
    assert(s.mode == GimbalMode::Off);
    std::puts("PASS CAN2 TX faults, partial group failure, zero retry and bus-off latch");

    cmd.gimbal_enable = 0;
    enableFollow();
    step();
    cmd.gimbal_enable = 1;
    imu(0,0);
    radio(1,0,0,0,false,0,0,500,-500);
    step();
    assert(!s.stick_ready && !s.yaw.voltage && !s.pitch.voltage);
    radio(1);
    step();
    assert(s.stick_ready);
    radio(1,0,0,0,false,0,0,500,-500);
    step();
    assert(s.yaw.voltage < 0 && s.pitch.voltage > 0 && g_wheel_status.follow.active);
    assert(g_wheel_status.follow.command.wz_rad_s == 0);
    radio(0);
    radio(1); // Even a subsequent valid frame in the same DMA batch must not override STOP.
    step();
    assert(g_wheel_status.follow.rc_stop);
    assert(s.mode == GimbalMode::Off && !mechanismSent[y] && !mechanismSent[p]);
    cmd.gimbal_enable = 0;
    enableFollow();
    step();
    cmd.gimbal_enable = 1;
    step();
    receive("STOP\n");
    step();
    assert(s.mode == GimbalMode::Off);
    std::puts("PASS VT13 centered right stick interlock, independent relative yaw, RC and USB stop");

    // VT13 扳机：每按一次计数 +1，奇偶控制逐格定位送弹开关。
    cmd.gimbal_enable = 0;
    enableFollow();
    step();
    assert(!g_wheel_status.follow.rc_trigger && s.feeder_trigger_count == 0 && !s.feeder_trigger_on);
    radio(1, 0, 0, 0, false, 0, 0, 0, 0, 1);
    step();
    assert(g_wheel_status.follow.rc_trigger && s.feeder_trigger_count == 1 && s.feeder_trigger_on);
    step();
    assert(s.feeder_state == State::Running && s.feeder_target_deg > 100.0f);
    assert(mechanismSent[f] > 0);
    radio(1, 0, 0, 0, false, 0, 0, 0, 0, 1);
    step();
    assert(s.feeder_trigger_count == 1 && s.feeder_state == State::Running);
    radio(1);
    step();
    assert(s.feeder_trigger_count == 1 && s.feeder_trigger_on && s.feeder_state == State::Running);
    radio(1, 0, 0, 0, false, 0, 0, 0, 0, 1);
    step();
    assert(s.feeder_trigger_count == 2 && !s.feeder_trigger_on);
    step();
    // 关闭后不中途停车，继续走完当前这一格。
    assert(s.feeder_state == State::Running && mechanismSent[f] > 0);
    radio(0);
    step();
    assert(s.feeder_trigger_count == 0 && !s.feeder_trigger_on);
    std::puts("PASS VT13 trigger toggles feeder slot indexing on/off and resets on stop");

    cmd.gimbal_enable = 0;
    enableFollow();
    step();
    cmd.gimbal_enable = 1;
    imu(10,10);
    step();
    assert(s.mode == GimbalMode::Imu);
    for (unsigned i = 0; i < kRcTimeoutMs / kPeriodMs; ++i) {
        yawFrame();
        step();
    }
    assert(s.mode == GimbalMode::Off && !mechanismSent[y] && !mechanismSent[p]);
    imu(10,10);
    step();
    assert(s.mode == GimbalMode::Off);
    std::puts("PASS VT13 loss overrides local hold, no implicit restart on CAN3 recovery");
}

static void testRadioStartup()
{
    const auto& s = g_wheel_status;
    const auto& f = s.follow;
    g_follow_scale = 1.0f; // 杆量系数单独测试，其余用例按 1:1 校验量程
    assert(f.rc_frames == 0 && f.rc_errors == 0 && f.yaw_frames == 0);
    radio(1, 660);
    run();
    stopped(State::Idle);
    radio(0);
    run();
    assert(f.armed);
    radio(1);
    run();
    assert(s.output.state == State::Running && s.output.active == kAllWheels && f.active);
    assert(f.command.vx_mps == 0 && f.command.vy_mps == 0 && f.command.wz_rad_s == 0);
    yawFrame();
    run();
    assert(s.output.state == State::Running && f.armed && f.yaw_frames == 1 && f.rc_frames == 3);
    std::puts("PASS VT13 boot: no DAP writes, no arming with a held stick, translation without yaw");

    const auto hold = [&](int mode, int x, int y, int keys, int yaw, int wheel = 0) {
        for (int tick = 0; tick < 1500; ++tick) {
            if (tick % 5 == 0) {
                radio(mode, x, y, keys, false, 0, wheel);
                yawFrame(yaw);
            }
            run();
            assert(f.active && f.armed && s.output.active == kAllWheels);
            assert(s.output.state == State::Running && f.rc_age_ms < 10 && f.yaw_age_ms < 10);
            for (int i = 0; i < 6; ++i) {
                assert(std::abs(int(s.output.target[i])) <= kMaxRcRpm);
                assert(std::abs(int(sent[i])) <= 3000);
            }
        }
    };
    const auto targets = [&](int a, int b, int c, int d, int e, int g) {
        const int wanted[] = {a, b, c, d, e, g};
        for (int i = 0; i < 6; ++i) {
            assert(std::abs(s.output.target[i] - wanted[i]) <= 1);
        }
    };
    enableFollow();
    hold(1, 660, 0, 0, 0);
    targets(rcRpm(1000), rcRpm(1000), rcRpm(1000), rcRpm(1000), rcRpm(850), rcRpm(850));
    hold(1, -660, 0, 0, 0);
    targets(-rcRpm(1000), -rcRpm(1000), -rcRpm(1000), -rcRpm(1000), -rcRpm(850), -rcRpm(850));
    hold(1, 0, -660, 0, 0);
    targets(rcRpm(1000), -rcRpm(1000), rcRpm(1000), -rcRpm(1000), 0, 0);
    hold(1, 0, 660, 0, 0);
    targets(-rcRpm(1000), rcRpm(1000), -rcRpm(1000), rcRpm(1000), 0, 0);
    hold(1, 660, 0, 0, 500);
    assert(f.command.vx_mps > 0 && f.command.vy_mps == 0 && f.command.wz_rad_s > 0);
    assert(s.output.target[4] > s.output.target[5] && s.output.target[0] > s.output.target[1]);
    radio(1);
    yawFrame();
    run(2);
    assert(f.command.vx_mps == 0 && f.command.wz_rad_s == 0);
    std::puts("PASS VT13 stick: forward, reverse, left, right, body translation with positive yaw");

    radio(2);
    run();
    hold(2, 660, -660, 0x01, 0, 660); // W; S ignores sticks and spin wheel
    targets(rcRpm(600), rcRpm(600), rcRpm(600), rcRpm(600), rcRpm(510), rcRpm(510));
    hold(2, 0, 0, 0x18, 0, -660); // Shift+D
    targets(-rcRpm(1000), rcRpm(1000), -rcRpm(1000), rcRpm(1000), 0, 0);
    hold(2, 0, 0, 0x0f, -1500);
    // 纯旋转：稳态角速度 = 15° × Kp + 积分限幅，再按俯仰等效臂换算成轮速。
    const float yawParam = (kFollowKp * 15.0f + kFollowMaxIntegral) * kMecanumYawArmM / kMecanumMpsPerRpm;
    const float yawRatio = yawParam > kMaxRcRpm ? kMaxRcRpm / yawParam : 1.0f;
    const int yawWheel = int(std::lround(yawParam * yawRatio));
    const int yawOmni = int(std::lround(kOmniYawRatio * yawParam * yawRatio));
    targets(-yawWheel, yawWheel, yawWheel, -yawWheel, -yawOmni, yawOmni);
    assert(!f.rc_errors && !f.yaw_errors && f.rc_frames > 2000);
    assert(g_wheel_cmd.mode == kRadioFollow && g_wheel_cmd.seq == 0);
    std::puts("PASS VT13 keyboard: 60%, Shift, opposing keys, wheel ignored, yaw-only rotation");

    // VT13 F/G/Z travel in the independent key frame, not the RM26 source keys.
    radio(2, 0, 0, (1 << 9) | (1 << 10) | (1 << 11));
    run(20);
    assert(lastKeyFrame[7] == (arm_keys::kVT13F | arm_keys::kVT13G | arm_keys::kVT13Z));
    radio(2);
    run(20);
    assert(lastKeyFrame[7] == 0);

    now += 6;
    run();
    stopped(State::Invalid);
    assert(f.rc_errors == 1 && !f.armed);
    enableFollow();
    const uint32_t before = f.rc_frames;
    radio(1, 660, 0, 0, false, 4); // stale partial frame, CRC would have been valid
    run();
    assert(f.rc_frames == before && f.command.vx_mps == 0);
    radio(1, 660);
    yawFrame(0, false);
    run();
    assert(f.rc_frames == before + 1 && f.yaw_errors == 1);
    assert(s.output.state == State::Running && f.active && f.command.vx_mps > 0);
    assert(f.command.wz_rad_s == 0);
    enableFollow();
    radio(0);
    run();
    stopped(State::Stop);
    std::puts("PASS VT13 hardware path: DMA gap, stale fragments, yaw rejection, reset and stop");
}

static void testFollowLink()
{
    auto& cmd = g_wheel_cmd;
    const auto& s = g_wheel_status;
    const auto& f = g_wheel_status.follow;
    g_follow_scale = 1.0f;
    cmd.mode = 3;
    cmd.seq = 0;
    run();
    stopped(State::Stop);
    assert(f.yaw_can == kYawCan);
    uint8_t data[8]{};
    heavy_yaw_pack(data, -2250, 0x1234, 1);
    const uint8_t golden[8] = {0x59, 1, 0xf7, 0x36, 1, 0, 0x12, 0x34};
    assert(std::memcmp(data, golden, 8) == 0);
    linkFrame(HEAVY_YAW_CAN_ID, data, 8, expected);
    linkFrame(0x205, data);
    linkFrame(0x002, data);
    linkFrame(HEAVY_YAW_CAN_ID, data, 8, linkPort, 1);
    run();
    assert(f.yaw_age_ms == UINT32_MAX);
    yawFrame(2250);
    radio(1);
    run();
    stopped(State::Stop);
    assert(!f.armed && f.yaw_deg == 22.5f);
    radio(0);
    run();
    radio(1, 500);
    run();
    stopped(State::Stop);
    assert(!f.armed);
    enableFollow();
    yawFrame(2250); // sequence wraps to zero
    run();
    assert(f.yaw_sequence == 0 && f.command.wz_rad_s == 5);
    assert(g_wheel_status.output.target[4] == 4 && g_wheel_status.output.target[5] == -4);
    for (int i = 0; i < kMaxRcRpm / kMaxStepRpm + 20; ++i) {
        if (!(i % 5)) { radio(1); }
        yawFrame(2250);
        run();
    }
    assert(std::abs(int(g_wheel_status.output.target[0]) - rcRpm(1000)) <= 1);
    assert(std::abs(int(g_wheel_status.output.target[4]) - rcRpm(412)) <= 1);
    assert(std::abs(int(g_wheel_status.output.target[1]) + rcRpm(1000)) <= 1);
    assert(std::abs(int(g_wheel_status.output.target[5]) + rcRpm(412)) <= 1);
    yawFrame(-2250);
    run();
    assert(f.command.wz_rad_s == -5);
    yawFrame(-1);
    run();
    assert(f.command.wz_rad_s == 0);
    std::puts("PASS separate yaw CAN, golden packet, sequence wrap, neutral arming, six-wheel yaw and slew");

    serial(0x71);
    serial(0xa9);
    radio(1, 300, -300, 0, false, true);
    run();
    assert(f.rc_forward == 0 && f.rc_left == 0);
    radio(1, 660, -330);
    run();
    assert(f.rc_forward == 1 && f.rc_left == 0.5f && f.ch2 == 660 && f.ch3 == -330);
    assert(f.command.vx_mps > 0 && f.command.vx_mps < 0.05f && f.command.vy_mps > 0);
    // 归一化杆量乘可调系数：1.0 时满杆到 kMaxRcRpm，0.5 时一半，负数按 0。
    const auto forwardStick = [&](int cycles) {
        for (int i = 0; i < cycles; ++i) {
            if (!(i % 5)) { radio(1, 660); }
            yawFrame(0);
            run();
            for (int rpm : g_wheel_status.output.target) { assert(std::abs(rpm) <= kMaxRcRpm); }
        }
    };
    g_follow_scale = 1.0f;
    forwardStick(900);
    assert(std::fabs(f.command.vx_mps - kMaxRcRpm * kMecanumMpsPerRpm) < 0.0001f);
    assert(std::abs(int(g_wheel_status.output.target[0]) - rcRpm(1000)) <= 1);
    assert(std::abs(int(g_wheel_status.output.target[4]) - rcRpm(850)) <= 1);
    g_follow_scale = 0.5f;
    forwardStick(900);
    assert(std::fabs(f.command.vx_mps - 0.5f * kMaxRcRpm * kMecanumMpsPerRpm) < 0.0001f);
    assert(std::abs(int(g_wheel_status.output.target[0]) - rcRpm(500)) <= 1);
    g_follow_scale = 2.0f; // 超过量程时混控按 kMaxRcRpm 截断
    forwardStick(900);
    assert(std::fabs(f.command.vx_mps - 2.0f * kMaxRcRpm * kMecanumMpsPerRpm) < 0.0001f);
    assert(g_wheel_status.output.target[0] == kMaxRcRpm);
    g_follow_scale = -1.0f; // 非法值按 0，停车
    forwardStick(900);
    assert(f.command.vx_mps == 0 && g_wheel_status.output.target[0] == 0);
    g_follow_scale = 1.0f;
    forwardStick(900);
    assert(std::fabs(f.command.vx_mps - kMaxRcRpm * kMecanumMpsPerRpm) < 0.0001f);
    assert(g_wheel_status.output.target[0] == kMaxRcRpm);
    std::puts("PASS VT13 full stick, adjustable follow scale and kMaxRcRpm limit");
    // Switching from the stick to a held key must never launch a new motion.
    radio(2, 0, 0, 1);
    yawFrame();
    run();
    stopped(State::Stop);
    assert(!f.armed);
    radio(2);
    run();
    stopped(State::Stop);
    enableFollow(2);
    radio(2, 0, 0, 0x05);
    run();
    assert(f.rc_forward == 0.6f && f.rc_left == 0.6f);
    radio(2, 0, 0, 0x1a);
    run();
    assert(f.rc_forward == -1 && f.rc_left == -1);
    radio(2, 0, 0, 0x0f);
    run();
    assert(f.rc_forward == 0 && f.rc_left == 0);
    assert(f.command.vx_mps == 0 && f.command.vy_mps == 0);
    radio(2, 0, 0, 0, true);
    radio(2);
    run();
    stopped(State::Invalid);
    assert(!f.armed);
    for (int error : {3,5,8}) {
        enableFollow();
        if (error == 8) { radio(1, 701); }
        else { radio(error); }  // illegal switch, pause
        run();
        stopped(State::Invalid);
    }
    enableFollow();
    radio(0);
    radio(1);
    run();
    stopped(State::Stop);
    assert(!f.armed);
    enableFollow();
    HAL_UART_ErrorCallback(&huart7);
    run();
    stopped(State::Invalid);
    std::puts("PASS VT13 DMA stream, split frame, N sticks, S keyboard, CRC, switch, pause and UART recovery");

    // A non-neutral request must not be hidden by a second frame in the same DMA read.
    radio(0);
    run();
    radio(1, 500);
    radio(1);
    yawFrame(1500);
    run();
    stopped(State::Stop);
    assert(!f.armed && !f.active);
    radio(0, 0, 0, 1);
    run();
    assert(!f.armed && !f.rc_neutral);
    radio(0);
    run();
    assert(f.armed && f.rc_neutral);
    radio(2, 0, 0, 3); // W + S cancel, but the keys are not released
    yawFrame(900);
    run();
    stopped(State::Stop);
    assert(!f.armed && !f.rc_neutral);
    enableFollow(2);
    radio(1, 0, -660);
    run();
    stopped(State::Stop);
    assert(!f.armed);
    std::puts("PASS VT13 neutral interlock on entry, batched frames and N/S handover");

    now = 0xfffffff0u;
    run(); // discard DMA contents after a simulated long scheduling gap
    // Yaw ageout only drops rotation; radio ageout still stops the chassis.
    enableFollow();
    for (int i = 1; i <= int(kYawTimeoutMs / kPeriodMs); ++i) {
        radio(1);
        heavy_yaw_pack(data, 4500, serialNo, 1);
        linkFrame(HEAVY_YAW_CAN_ID, data);
        run();
        assert(f.active && s.output.state == State::Running);
    }
    assert(f.yaw_age_ms == UINT32_MAX && f.command.wz_rad_s == 0);
    enableFollow();
    for (int i = 1; i <= int(kRcTimeoutMs / kPeriodMs); ++i) {
        yawFrame(500);
        run();
        if (i < int(kRcTimeoutMs / kPeriodMs)) { assert(f.active); }
    }
    stopped(State::Timeout);
    radio(1);
    yawFrame();
    run();
    stopped(State::Timeout);
    assert(!f.armed);
    enableFollow();
    heavy_yaw_pack(data, 500, serialNo - 1, 1);
    linkFrame(HEAVY_YAW_CAN_ID, data);
    run();
    assert(f.yaw_deg == 0 && f.yaw_age_ms == kPeriodMs);
    uint32_t yawErrors = f.yaw_errors;
    yawFrame(0, false);
    yawFrame();
    run();
    assert(f.yaw_errors == yawErrors + 1 && f.command.wz_rad_s == 0);
    assert(s.output.state == State::Running && f.active);
    enableFollow();
    yawErrors = f.yaw_errors;
    linkFrame(HEAVY_YAW_CAN_ID, data, 7);
    run();
    assert(f.yaw_errors == yawErrors + 1 && f.command.wz_rad_s == 0);
    assert(s.output.state == State::Running && f.active);
    enableFollow();
    yawErrors = f.yaw_errors;
    data[2] = 0x7f;
    linkFrame(HEAVY_YAW_CAN_ID, data);
    run();
    assert(f.yaw_errors == yawErrors + 1 && f.command.wz_rad_s == 0);
    assert(s.output.state == State::Running && f.active);
    std::puts("PASS independent VT13/yaw timeout, tick wrap, duplicate, out-of-order and invalid yaw");

    enableFollow();
    receive("STOP\n");
    run(2);
    stopped(State::Stop);
    assert(!f.armed);
    enableFollow();
    uint32_t linkErrors = f.yaw_errors;
    linkStats.bus_off = true;
    run();
    assert(f.yaw_errors == linkErrors + 1 && s.output.state == State::Running && f.active);
    linkStats.bus_off = false;
    run();
    assert(s.output.state == State::Running && f.active);
    enableFollow();
    linkErrors = f.yaw_errors;
    ++linkStats.rx_lost;
    run();
    assert(f.yaw_errors == linkErrors + 1 && s.output.state == State::Running && f.active);
    enableFollow();
    failId = 0x1ff;
    run(2);
    stopped(State::CanFault);
    enableFollow();
    run(6, 31);
    run();
    stopped(State::Offline);
    assert(!f.armed);
    std::puts("PASS USB STOP, link fault decoupled, wheel disconnect and TX failure latch");

    cmd.mode = 4;
    cmd.forward = 2000;
    cmd.left = 0;
    cmd.yaw = 1000;
    run();
    stopped(State::Stop);
    cmd.seq = 1;
    for (int i = 0; i < 220; ++i) {
        yawFrame(0);
        run();
    }
    assert(f.active && g_wheel_status.output.target[0] == 2000 && g_wheel_status.output.target[4] == 1700);
    cmd.seq = 0;
    run();
    stopped(State::Stop);
    cmd.forward = 300;
    cmd.seq = 1;
    for (uint32_t i = 0; i < kPulseMs / kPeriodMs; ++i) {
        yawFrame(i < 40 ? 0 : -500);
        run();
        assert(f.active);
        if (i == 39) {
            assert(g_wheel_status.output.target[0] == 300 && g_wheel_status.output.target[4] == 255);
        }
        if (i >= 40) { assert(f.command.wz_rad_s < 0); }
    }
    run();
    stopped(State::Timeout);
    cmd.seq = 2;
    run();
    assert(f.active);
    cmd.seq = 0;
    run();
    stopped(State::Stop);
    cmd.seq = 3;
    run();
    run(kYawTimeoutMs / kPeriodMs);
    stopped(State::Timeout);
    yawFrame();
    run();
    stopped(State::Timeout);
    std::puts("PASS DAP follow with live board yaw, one-second limit, explicit stop and stale yaw");

    // A stationary gimbal and ideal wheel tracking. The plant integrates measured
    // wheel RPM using the drawing dimensions, not the yaw PID's requested rate.
    cmd.mode = 3;
    run();
    for (double offset : {5.0, -10.0, 45.0, -90.0, 179.0, -179.0}) {
        enableFollow();
        double angle = offset;
        for (int i = 0; i < 2000; ++i) {
            if (!(i % 5)) { radio(1); }
            if (!(i % 2)) { yawFrame(int(std::lround(angle * 100))); }
            const auto& rpm = g_wheel_status.output.target;
            for (int j = 0; j < 6; ++j) { feedback(j + 1, rpm[j] * kForwardSign[j]); }
            const double arm = 0.395;
            const double mps = 3.141592653589793 * 0.15776 * 187 / (60 * 3591);
            const double wz = (rpm[0] - rpm[1] - rpm[2] + rpm[3]) * mps / (4 * arm);
            angle -= wz * 0.002 * 180 / 3.141592653589793;
            Chassis_Control();
            now += 2;
            assert(f.active && std::fabs(f.measured.wz_rad_s - wz) < 1e-5);
            if (!i) { assert(offset * rpm[0] > 0 && offset * rpm[4] > 0 && offset * rpm[5] < 0); }
        }
        assert(std::fabs(angle) < 3 && f.command.wz_rad_s == 0);
        for (int rpm : g_wheel_status.output.target) { assert(rpm == 0); }
    }
    radio(0);
    run();
    stopped(State::Stop);
    std::puts("PASS ideal closed-loop yaw convergence for six offsets from -179 to +179 deg");
}

static void testTrajectory()
{
    auto& cmd = g_wheel_cmd;
    const auto& s = g_wheel_status;
    const auto& path = s.trajectory;
#if CHASSIS_ENABLE_TIMED_WHEEL_TESTS
    cmd.mode = kProbeTrajectory;
    cmd.seq = 1;  // stale command during handover
    cmd.forward = -999;
    cmd.yaw = -999;
    run(60);
    stopped(State::Stop);
    assert(!path.phase);
    cmd.seq = 0;
    run();

    // Simulate every control tick, including a HAL tick wrap during the first cycle.
    now = UINT32_MAX - 15399U;
    run();
    cmd.seq = 1;
    const int targets[3][6] = {
        {232,  232,  232,  232, 198, 198},
        {232, -232,  232, -232,   0,   0},
        {144, -144, -144,  144,  59, -59}
    };
    for (uint32_t ms = 0; ms < 90000; ms += kPeriodMs) {
        run();
        const unsigned phase = (ms / 10000) % 3;
        assert(path.elapsed_ms == ms && path.phase == phase + 1 && path.cycle == ms / 30000 + 1);
        assert(!s.follow.active && s.output.state == State::Running && s.output.active == kAllWheels);
        // Current can oppose the target during a transition. Verify both CAN slots
        // against the controller output throughout the ramp and the steady phase.
        assert(sent[4] == s.output.current[4]);
        assert(sent[5] == -s.output.current[5]);
        if (ms % 10000 >= 100) {  // allow the shared wheel speed ramp to settle
            for (unsigned i = 0; i < kWheelCount; ++i) {
                assert(s.output.target[i] == targets[phase][i]);
            }
        }
    }
    run();
    stopped(State::Stop);
    assert(!path.phase && path.elapsed_ms == 90000);
    for (int rpm : s.output.target) { assert(rpm == 0); }
    run(600);
    stopped(State::Stop);
    assert(path.elapsed_ms == 90000);
    std::puts("PASS DAP trajectory: forward, left, CCW x3, exact 10 s phases, tick wrap, 90 s stop");

    const auto start = [&]() {
        cmd.seq = 0;
        run();
        stopped(State::Stop);
        cmd.seq = 1;
        run();
        assert(path.phase == 1 && path.cycle == 1 && path.elapsed_ms == 0);
    };
    // A command sent to a detached MC02 must not launch later when the wheels reconnect.
    cmd.seq = 0;
    run(6, 0);
    cmd.seq = 1;
    run(1, 0);
    stopped(State::Offline);
    run(8);
    stopped(State::Offline);
    assert(!path.phase);
    start();
    now += kPulseMs;
    run(2);
    stopped(State::Timeout);
    start();
    cmd.seq = 0;
    run();
    stopped(State::Stop);
    start();
    receive("STOP\n");
    run(3);
    stopped(State::Stop);
    start();
    cmd.seq = 2;
    run();
    stopped(State::Invalid);
    start();
    run(6, 0x1F);
    run(10);
    stopped(State::Offline);
    assert(!path.phase);
    start();
    failId = 0x1ff;
    run(4);
    stopped(State::CanFault);
    start();
    feedback(5, 0, kStopTemperatureC);
    run(1, 0x2F);
    run(4);
    stopped(State::MotorFault);
    start();
    radio(1);
    run();
    run(kRcTimeoutMs / kPeriodMs);
    stopped(State::Timeout);
    start();
    radio(0);
    run();
    stopped(State::Stop);
    run(60);
    stopped(State::Stop);
    start();
    cmd.mode = kRadioFollow;
    run();
    stopped(State::Stop);
    assert(!path.phase && !s.follow.armed);
    std::puts("PASS DAP trajectory: rearm, STOP, invalid sequence, wheel/CAN faults, RC loss and handover");

    // Same output-shaft RPM despite different reductions. Switching modes with
    // a stale seq must not start a run or inherit any of the previous setpoints.
    cmd.mode = kProbeEqualWheelSpeed;
    cmd.rpm = -2000;
    cmd.seq = 1;
    run(60);
    stopped(State::Stop);
    start();
    int previous[kWheelCount]{};
    for (unsigned ms = 0; ms < 10000; ms += kPeriodMs) {
        if (ms) { run(); }
        assert(path.elapsed_ms == ms && path.phase == 1 && path.cycle == 1);
        assert(s.output.active == kAllWheels && !s.follow.active);
        for (int i = 0; i < kWheelCount; ++i) {
            const int rotor = s.output.target[i];
            assert(rotor >= previous[i] && rotor - previous[i] <= 10);
            assert(std::abs(int(sent[i])) <= 3000);
            if (ms >= 160) {
                assert(rotor == (i < 4 ? 768 : 631));
                assert(std::fabs(rotor / (i < 4 ? 3591.0/187 : 268.0/17) - 40.0) < 0.03);
            }
            previous[i] = rotor;
        }
    }
    run();
    stopped(State::Stop);
    assert(!path.phase && path.elapsed_ms == 10000);
    run(550);
    stopped(State::Stop);
    assert(path.elapsed_ms == 10000);
    std::puts("PASS mode 6: equal 40 wheel RPM, 768/631 rotor targets, ramp, 10 s stop and no replay");
    start();
    cmd.seq = 0;
    run();
    stopped(State::Stop);
    start();
    run(6, 0x1f);
    stopped(State::Offline);
    run(6);
    stopped(State::Offline);
    start();
    cmd.mode = kProbeTrajectory;
    run();
    stopped(State::Stop);
    assert(!path.phase);
    std::puts("PASS mode 6: stop, feedback loss, no automatic restart, handover to original mode 5");
#else
    for (uint32_t mode : {5U, 6U}) {
        // A stale command or a fresh 0 -> 1 must never arm either disabled mode.
        cmd.mode = 1;
        cmd.seq = 0;
        run();
        cmd.id = 5;
        cmd.rpm = 200;
        cmd.seq = 1;
        run();
        assert(s.output.active == 16);
        cmd.mode = mode;
        run();
        stopped(State::Invalid);
        cmd.seq = 0;
        run();
        stopped(State::Stop);
        cmd.seq = 1;
        run();
        stopped(State::Invalid);
        assert(!path.phase && !path.cycle && !path.elapsed_ms);
        for (int rpm : s.output.target) { assert(rpm == 0); }
    }
    std::puts("PASS disabled modes 5 and 6: cancel active pulse and reject stale and new commands");
#endif
}

// Exercise the real 512-byte DMA reader, VT13 interlocks, TX completion and arm parser.
static void testArmForward(const char* path)
{
    assert(txReady == !kCan2MonitorOnly);
    auto& s = g_arm_relay;
    uint8_t frame[39]{0xa5,30,0,0,0,2,3};
    frame[32] = 63;
    frame[34] = 0x26;
    auto stamp = [&](unsigned t) {
        frame[35] = uint8_t(t);
        frame[36] = uint8_t(t >> 8);
        append_CRC8_check_sum(frame,5);
        append_CRC16_check_sum(frame,39);
    };
    auto send = [&]() { for (uint8_t b : frame) serial(b); };
    auto complete = [&](bool reset = false) {
        uint8_t expected[39];
        std::memcpy(expected,frame,39);
        expected[31] = (expected[31] & 0x7fU) | (reset ? 0x80U : 0U);
        append_CRC16_check_sum(expected,39);
        assert(txBytes && !std::memcmp(txBytes, expected, 39));
        HAL_UART_TxCpltCallback(&huart10);
        txBytes = nullptr;
    };
    FILE* fp = path ? std::fopen(path,"rb") : nullptr;
    assert(!path || fp);
    arm_link::Receiver peer;
    auto& keys = g_arm_relay_keys;
    unsigned resetFrames = 0, resetEdges = 0;
    bool prevReset = false;
    unsigned n = 0;
    for (;; ++n) {
        if (fp) {
            size_t len = std::fread(frame,1,39,fp);
            if (!len) { assert(std::feof(fp)); break; }
            assert(len == 39);
        } else {
            if (n == 80) break;
            frame[31] = uint8_t((n & 7u) | (n>=13 && n<17 ? 0x80u : 0u));
            stamp(65500 + 40*n);
        }
        radio(0);
        unsigned cut = n % 40;
        for (unsigned i=0;i<cut;++i) serial(frame[i]);
        run();
        for (unsigned i=cut;i<39;++i) serial(frame[i]);
        radio(0);
        run();
        assert(s.accepted == n+1 && s.radio_ok == 2*(n+1) && !s.radio_bad);
        assert(keys.rx_keys == frame[31]);
        if (frame[31] & 0x80) ++resetFrames;
        assert(keys.rx_reset_frames == resetFrames);
        assert(!g_wheel_status.follow.active);
        if (!kCan2MonitorOnly) {
            assert(txBytes && s.started == n+1);
            for (unsigned i=0;i<39;++i) assert(peer.feed(txBytes[i],now) == (i==38));
            assert(peer.sample.online == frame[32] && !std::memcmp(peer.sample.q, frame+7,24));
            const bool expectReset = kCBoardReset && (frame[31] & kArmResetMask);
            assert(peer.sample.keys == (kCBoardReset ? frame[31] : (frame[31] & 0x7f)));
            const bool resetBit = (peer.sample.keys & kArmResetMask) != 0;
            if (resetBit && !prevReset) ++resetEdges;
            prevReset = resetBit;
            complete(expectReset);
            assert(keys.tx_keys == peer.sample.keys);
            assert(keys.tx_reset_frames == (kCBoardReset ? resetFrames : 0u));
        } else assert(!txBytes);
        run(18);
    }
    if (fp) std::fclose(fp);
    else assert(resetFrames == 4 && resetEdges == (kCBoardReset ? 1u : 0u));
    std::printf("RM26 reset: RX %u frames, arm parser %u rising edges\n",resetFrames,resetEdges);
    assert(n>1 && (kCan2MonitorOnly || s.completed == n));
    std::printf("PASS %u RM26 frames through actual UART7 DMA wrap, VT13 and USART10 path\n", n);
    if (kCan2MonitorOnly) return;
    send(); run(); assert(!txBytes && s.stale == 1);
    unsigned t = s.source_ms;
    frame[31] = 0;
    frame[34] = 0; stamp(++t); send(); run(); assert(!txBytes && s.invalid == 1);
    frame[34] = 0x26; stamp(++t); frame[37] ^= 1; send(); run();
    assert(!txBytes && s.crc16_errors == 1);
    frame[4] ^= 1; send(); run(); assert(!txBytes && s.crc8_errors >= 1);
    // A complete nested remote-control frame inside a valid A5 must never reach receiveRadio.
    uint16_t at = capacity - dma.remaining;
    radio(1,660);
    for (unsigned i=0;i<21;++i) frame[7+i] = uartBytes[(at+i)%capacity];
    dma.remaining = capacity-at;
    frame[5] = 3; stamp(++t);
    unsigned rc = s.radio_ok;
    send(); run(); assert(s.radio_ok == rc && s.other_frames == 1 && !txBytes);
    frame[5] = 2;
    std::memset(frame+7,0,24);
    frame[33] = 4; frame[32] = 1;
    stamp(++t); send(); run(); assert(txBytes);
    uint8_t saved[39]; std::memcpy(saved,txBytes,39);
    stamp(++t); send(); run();
    stamp(++t); send(); run();
    assert(s.replaced == 1 && !std::memcmp(txBytes,saved,39));
    HAL_UART_TxCpltCallback(&huart10);
    run(); complete();
    txResult = HAL_BUSY;
    stamp(++t); send(); run(22); assert(!txBytes && s.expired == 1);
    txResult = HAL_OK;
    radio(0); run(); radio(1); run(); assert(g_wheel_status.follow.active);
    radio(0); stamp(++t); send(); radio(1); run();
    assert(!g_wheel_status.follow.active);
    complete();
    HAL_UART_ErrorCallback(&huart10);
    stamp(++t); send(); run(); complete();
    assert(s.tx_errors == 1);
    run(82); stamp(3); send(); run(); complete();
    std::puts("PASS RM26 faults, duplicate, CRC, nested RC, TX busy, expiry, STOP and restart");
    // Same-poll 40 ms pair. Preserve the active DMA cache line until TC.
    frame[32] = 63; frame[33] = 0;
    auto inject = [&](unsigned ms) { stamp(ms); send(); };
    const unsigned before = s.replaced;
    auto& timing = g_arm_relay_timing;
    const unsigned pairs = timing.pair_starts;
    inject(43); std::memcpy(saved,frame,39); inject(83); run();
    assert(txBytes && !std::memcmp(txBytes,saved,39) && s.replaced == before);
    assert(timing.pair_starts == pairs + 1);
    run(); assert(!std::memcmp(txBytes,saved,39));
    HAL_UART_TxCpltCallback(&huart10); txBytes = nullptr;
    run(); complete();
    assert(!timing.rx_gap_ms && timing.tx_gap_ms <= 6);
    // Fault and state transitions supersede the older pending pose.
    inject(123); frame[33] = 4; inject(163); run(); complete();
    frame[33] = 0; inject(203); frame[32] = 1; inject(243); run(); complete();
    frame[32] = 63;
    assert(s.replaced == before+2);
    // Three frames must not become an unbounded playback queue.
    inject(283); inject(323); inject(363); run(); complete();
    assert(s.replaced == before+4);
    // A busy HAL must not replay the older sample on the next poll.
    txResult = HAL_BUSY;
    inject(403); inject(443); run(); assert(!txBytes);
    txResult = HAL_OK; run(); complete(); assert(s.replaced == before+5);
    // The measured 114 ms upstream pause remains visible on BOTH sides.
    const unsigned rxLate = timing.rx_late, txLate = timing.tx_late;
    run(56); inject(483); inject(523); run(); complete();
    assert(timing.rx_late == rxLate+1 && timing.tx_late == txLate+1);
    assert(timing.rx_max_ms >= 114 && timing.tx_max_ms >= 114);
    assert(s.replaced == before+6 && timing.pair_starts == pairs+1);
    // CRC loss after a pair must flush both pending samples.
    inject(563); inject(603); stamp(643); frame[37] ^= 1; send(); run();
    assert(!txBytes); run(); assert(!txBytes);
    std::puts("PASS RM26 same-poll pair, overload, fault priority, busy, timeout and CRC flush");
    // An earlier pending high must not replay after a newer release, or vice versa.
    const unsigned high = keys.tx_reset_frames;
    frame[31]=0x85; inject(683); frame[31]=5; inject(723); run(); complete();
    assert(keys.tx_keys==5 && keys.tx_reset_frames==high);
    frame[31]=5; inject(763); frame[31]=0x85; inject(803); run(); complete();
    assert(keys.tx_keys==5 && keys.tx_reset_frames==high);
    frame[31]=0; inject(843); run(); complete();
    assert(!keys.tx_keys && keys.tx_reset_frames==high);
    if (kCBoardReset) {
        unsigned stampMs = 843;
        auto tick = [&](int mode, bool bit, bool expected = false, bool bad = false) {
            radio(mode,0,0,0,bad);
            frame[31] = bit ? 0x85 : 5;
            inject(stampMs+=40);
            run();
            assert(txBytes);
            for (unsigned i=0;i<39;++i) assert(peer.feed(txBytes[i],now) == (i==38));
            assert(peer.sample.keys == (expected ? 0x85 : 5));
            complete(expected);
            run(19);
        };
        auto released = [&]() { for (int i=0;i<6;++i) tick(0,false); };
        run(60);
        for (int i=0;i<6;++i) tick(0,true); // high at recovery
        released();
        for (int i=0;i<30;++i) tick(8,false); // VT13 left alone must not reset
        released();
        tick(1,true); tick(0,true); // no late action when returning to C
        released(); tick(4,true); tick(0,true); // pause
        released(); tick(0,true,false,true); tick(0,true); // corrupt radio
        released(); frame[32]=61; tick(0,true); frame[32]=63; tick(0,true);
        released(); frame[33]=4; tick(0,true); frame[33]=0; tick(0,true);
        released(); frame[33]=2; tick(0,true); frame[33]=0; tick(0,true);
        released(); run(60); tick(0,true);
        assert(keys.tx_reset_frames==high && keys.vt13_requests==0);
        for (int homed=0;homed<=1;++homed) {
            frame[33]=uint8_t(homed);
            released();
            for (int i=0;i<4;++i) tick(0,true,true);
            tick(0,true); tick(0,true); // stuck high expires
            tick(0,false);
        }
        assert(keys.tx_reset_frames==high+8);
        released(); tick(0,true,true); tick(4,true); tick(0,true);
        assert(keys.tx_reset_frames==high+9 && !keys.vt13_requests);
        std::puts("PASS C-board key: relative flags 0/1, pause, outage, reconnect, fault and stuck bit");
        return;
    }
    std::puts("PASS old controller bit7 blocked, external keys preserved");

    // A radio mode argument of 8 packs bit 63 (left), 4 packs bit 62 (pause).
    // One radio sample per 20 ms, a new RM26 every 40 ms.
    frame[31]=0x45; frame[33]=1;
    unsigned ms = 843, step = 0;
    auto sample = [&](int mode, bool expect=false, bool bad=false, int x=0) {
        radio(mode,x,0,0,bad);
        if (step++ % 2 == 0) inject(ms+=40);
        run();
        if (step % 2 == 1) {
            assert(txBytes);
            for (unsigned i=0;i<39;++i) assert(peer.feed(txBytes[i],now) == (i==38));
            assert(peer.sample.keys == (expect ? 0xc5 : 0x45));
            complete(expect);
        } else assert(!txBytes);
        run(9);
    };
    auto repeat = [&](int mode, unsigned count) {
        for (unsigned i=0; i<count; ++i) sample(mode);
    };
    repeat(8,56); repeat(0,10);  // Held at link acquisition.
    repeat(8,20); repeat(0,10);  // Short press.
    repeat(9,54); repeat(0,10);  // N mode.
    repeat(16,54); repeat(0,10); // Right key.
    repeat(8,54); sample(12); repeat(0,11); // Pause dominates.
    repeat(8,54); sample(0,false,true); repeat(0,11);
    repeat(8,54); sample(8,false,false,660); repeat(0,11);
    repeat(8,54); run(60); repeat(0,10);
    repeat(8,54); frame[32]=61; repeat(8,2); frame[32]=63; repeat(0,10);
    repeat(8,54); frame[33]=0; repeat(8,2); frame[33]=1; repeat(0,10);
    assert(!keys.vt13_requests && !keys.tx_reset_frames);
    repeat(8,56); // No action until a stable release.
    assert(keys.vt13_left && !keys.vt13_requests);
    repeat(0,2);
    assert(!keys.vt13_left && keys.vt13_requests==1);
    for (int i=0;i<8;++i) sample(0,true);
    repeat(0,12);
    assert(keys.tx_reset_frames==4 && keys.vt13_requests==1 && keys.tx_keys==0x45);
    repeat(8,54); repeat(0,2); sample(4); repeat(0,11);
    assert(keys.vt13_requests==2 && keys.tx_reset_frames==4);
    std::puts("PASS VT13 left release: 1 pulse, 4 CRC-valid frames; pause, mode, link and source guards");
}
