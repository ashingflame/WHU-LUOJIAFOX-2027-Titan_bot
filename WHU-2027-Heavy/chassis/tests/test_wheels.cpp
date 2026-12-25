// PC test. Only the MCU, RTOS and CAN FIFO are simulated.
#include "app_chassis.h"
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
void bspFdcanInitBus(FDCAN_HandleTypeDef* bus) { assert(bus == expected); }
bool bspFdcanGetStats(FDCAN_HandleTypeDef* bus, BspFdcanStats* out)
{
    assert(bus == expected);
    *out = stats;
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

int main()
{
    Chassis_Init();
    assert(initMask == (1 << (kWheelCan - 1)));
    assert(MotorBase::motorCount() == 6);
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        const float reduction = i < 4 ? 3591.0f / 187.0f : 268.0f / 17.0f;
        assert(MotorBase::motorAt(i)->reductionRatio() == reduction);
    }
    Chassis_Control();
    stopped(State::Idle);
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
    // Inject rotor feedback, then check the actual DjiMotor output-shaft conversion.
    for (uint8_t i = 0; i < kWheelCount; ++i) {
        feedback(i + 1, g_wheel_status.output.target[i] * kForwardSign[i]);
        auto* motor = static_cast<DjiMotor*>(MotorBase::motorAt(i));
        const double speedMmS = motor->data().velocity_rad_s * (i < 4 ? 78.88 : 76.2);
        assert(std::abs(speedMmS - 129.05) < 0.05);
    }
    Chassis_Control();
    for (int i = 0; i < 6; ++i) assert(g_wheel_status.feedback.rpm[i] == (i < 4 ? 300 : 255));
    checkTargets("V -300 0 0\n",-300,-300,-300,-300,-255,-255);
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
    assert(g_wheel_status.output.target[4] == -int(kMaxStepRpm*kOmniYawRatio + 0.5f));
    // Independent expectations from the measured wheel geometry, not the firmware ratio.
    checkTargets("V 0 0 400\n",400,-400,-400,400,-165,165);
    for (int i = 0; i < 4; ++i) assert(sent[i] < 0);
    checkTargets("V 0 0 -1000\n",-1000,1000,1000,-1000,412,-412);
    checkTargets("V 200 50 -100\n",150,250,350,50,211,129);
    checkTargets("V 800 800 0\n",1000,0,1000,0,425,425);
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
    const char* invalid[] = {"W 0 0\n","W 7 50\n","W 6 1001\n","W 1 100x\n",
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

    cmd.mode = 2;
    run();
    stopped(State::Stop);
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
    const int mixed[] = {150,250,350,50,211,129};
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
}
