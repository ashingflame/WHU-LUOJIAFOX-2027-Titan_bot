// PC test. Only the MCU, RTOS and CAN FIFO are simulated.
#include "app_chassis.h"
#include "chassis_follow.hpp"
#include "usart.h"
#include "yaw_link.h"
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
static BspFdcanObserver observer = nullptr;
static BspFdcanStats linkStats{};
static BspFdcanStats stats{};
static uint32_t now = 0, space = 4, failId = 0;
static int initMask = 0, frames = 0;
static int16_t sent[8]{};

void Error_Handler() { std::abort(); }
void MX_FDCAN1_Init() { initMask |= 1; }
void MX_FDCAN2_Init() { initMask |= 2; }
void MX_FDCAN3_Init() { initMask |= 4; }
uint32_t HAL_GetTick() { return now; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef*) { return space; }
FDCAN_HandleTypeDef* bspFdcanGetHandle(uint8_t index) { return &ports[index - 1]; }
void bspFdcanInitBus(FDCAN_HandleTypeDef* bus) { assert(bus == expected || bus == linkPort); }
bool bspFdcanAddObserver(BspFdcanObserver callback)
{
    assert(!observer);
    observer = callback;
    return true;
}
bool bspFdcanGetStats(FDCAN_HandleTypeDef* bus, BspFdcanStats* out)
{
    assert(bus == expected || bus == linkPort);
    *out = bus == expected ? stats : linkStats;
    return true;
}
bool bspFdcanSend(FDCAN_HandleTypeDef* bus, uint32_t id, const uint8_t* bytes, uint8_t len)
{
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

int main(int argc, char** argv)
{
    Chassis_Init();
    assert(initMask == ((1 << (kWheelCan - 1)) | (1 << (kYawCan - 1))));
    assert(linkPort != expected && observer && g_wheel_cmd.mode == kRadioFollow);
    assert(MotorBase::motorCount() == 6);
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        const float reduction = i < 4 ? 3591.0f / 187.0f : 268.0f / 17.0f;
        assert(MotorBase::motorAt(i)->reductionRatio() == reduction);
    }
    now += 15; // UART DMA starts before the scheduler. No command has arrived yet.
    Chassis_Control();
    stopped(State::Idle);
    assert(!g_wheel_status.follow.armed && !g_wheel_status.follow.active);
    if (argc > 1) {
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
    observer(port, &hdr, payload, len);
}

static DMA_HandleTypeDef dma{};
UART_HandleTypeDef huart7{&dma};
static uint8_t* uartBytes;
static uint16_t capacity;
static bool dmaReady, uartReady;
void MX_DMA_Init() { dmaReady = true; }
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
                  unsigned splitCycles = 0, int wheel = 0)
{
    uint8_t bytes[21] = {0xa9, 0x53};
    const uint64_t fields = 1024ULL | (1024ULL << 11) | (uint64_t(1024 + x) << 22)
                          | (uint64_t(1024 + y) << 33) | (uint64_t(mode) << 44)
                          | (uint64_t(1024 + wheel) << 49);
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

// Fresh MCU process. Only UART DMA, yaw CAN and motor feedback feed the task.
// No writes to g_wheel_cmd, no USB commands.
static void testRadioStartup()
{
    const auto& s = g_wheel_status;
    const auto& f = s.follow;
    assert(f.rc_frames == 0 && f.rc_errors == 0 && f.yaw_frames == 0);
    radio(1, 660);
    run();
    stopped(State::Idle);
    radio(0);
    run();
    assert(f.armed);
    radio(1);
    run();
    stopped(State::Timeout); // no yaw, including on the first enable
    yawFrame();
    run();
    stopped(State::Timeout);
    assert(!f.armed && f.rc_frames == 3 && f.yaw_frames == 1);
    std::puts("PASS VT13 boot: no DAP writes, no arming with a held stick or missing yaw");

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
                assert(std::abs(int(s.output.target[i])) <= 1000);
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
    targets(1000, 1000, 1000, 1000, 850, 850);
    hold(1, -660, 0, 0, 0);
    targets(-1000, -1000, -1000, -1000, -850, -850);
    hold(1, 0, -660, 0, 0);
    targets(1000, -1000, 1000, -1000, 0, 0);
    hold(1, 0, 660, 0, 0);
    targets(-1000, 1000, -1000, 1000, 0, 0);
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
    targets(600, 600, 600, 600, 510, 510);
    hold(2, 0, 0, 0x18, 0, -660); // Shift+D
    targets(-1000, 1000, -1000, 1000, 0, 0);
    hold(2, 0, 0, 0x0f, -1500);
    targets(-1000, 1000, 1000, -1000, -412, 412);
    assert(!f.rc_errors && !f.yaw_errors && f.rc_frames > 2000);
    assert(g_wheel_cmd.mode == kRadioFollow && g_wheel_cmd.seq == 0);
    std::puts("PASS VT13 keyboard: 60%, Shift, opposing keys, wheel ignored, yaw-only rotation");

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
    stopped(State::Invalid);
    assert(f.rc_frames == before + 1 && f.yaw_errors == 1);
    enableFollow();
    radio(0);
    run();
    stopped(State::Stop);
    std::puts("PASS VT13 hardware path: DMA gap, stale fragments, yaw rejection, reset and stop");
}

static void testFollowLink()
{
    auto& cmd = g_wheel_cmd;
    const auto& f = g_wheel_status.follow;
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
    for (int i = 0; i < 120; ++i) {
        if (!(i % 5)) { radio(1); }
        yawFrame(2250);
        run();
    }
    assert(g_wheel_status.output.target[0] == 1000 && g_wheel_status.output.target[4] == 412);
    assert(g_wheel_status.output.target[1] == -1000 && g_wheel_status.output.target[5] == -412);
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
    assert(f.command.vx_mps > 0 && f.command.vx_mps < 0.01f && f.command.vy_mps > 0);
    for (int i = 0; i < 900; ++i) {
        if (!(i % 5)) { radio(1, 660); }
        yawFrame(0);
        run();
        for (int rpm : g_wheel_status.output.target) { assert(std::abs(rpm) <= 1000); }
    }
    assert(std::fabs(f.command.vx_mps - 1000 * kMecanumMpsPerRpm) < 0.0001f);
    assert(g_wheel_status.output.target[0] == 1000 && g_wheel_status.output.target[4] == 850);
    std::puts("PASS VT13 full stick and yaw still limited to 1000 RPM");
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
    for (int missing = 0; missing < 2; ++missing) {
        enableFollow();
        const int cycles = (missing == 0 ? kYawTimeoutMs : kRcTimeoutMs) / kPeriodMs;
        for (int i = 1; i <= cycles; ++i) {
            if (missing == 0) {
                radio(1);
                heavy_yaw_pack(data, 4500, serialNo, 1);
                linkFrame(HEAVY_YAW_CAN_ID, data);
            } else { yawFrame(500); }
            run();
            if (i < cycles) { assert(f.active); }
        }
        stopped(State::Timeout);
        radio(1);
        yawFrame();
        run();
        stopped(State::Timeout);
        assert(!f.armed);
    }
    enableFollow();
    heavy_yaw_pack(data, 500, serialNo - 1, 1);
    linkFrame(HEAVY_YAW_CAN_ID, data);
    run();
    assert(f.yaw_deg == 0 && f.yaw_age_ms == kPeriodMs);
    yawFrame(0, false);
    yawFrame();
    run();
    stopped(State::Invalid);
    enableFollow();
    linkFrame(HEAVY_YAW_CAN_ID, data, 7);
    run();
    stopped(State::Invalid);
    enableFollow();
    data[2] = 0x7f;
    linkFrame(HEAVY_YAW_CAN_ID, data);
    run();
    stopped(State::Invalid);
    std::puts("PASS independent VT13/yaw timeout, tick wrap, duplicate, out-of-order and invalid yaw");

    enableFollow();
    receive("STOP\n");
    run(2);
    stopped(State::Stop);
    assert(!f.armed);
    enableFollow();
    linkStats.bus_off = true;
    run();
    linkStats.bus_off = false;
    run();
    stopped(State::CanFault);
    enableFollow();
    ++linkStats.rx_lost;
    run();
    stopped(State::CanFault);
    enableFollow();
    failId = 0x1ff;
    run(2);
    stopped(State::CanFault);
    enableFollow();
    run(6, 31);
    run();
    stopped(State::Offline);
    assert(!f.armed);
    std::puts("PASS USB STOP, link bus-off, RX loss, wheel disconnect and TX failure latch");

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
