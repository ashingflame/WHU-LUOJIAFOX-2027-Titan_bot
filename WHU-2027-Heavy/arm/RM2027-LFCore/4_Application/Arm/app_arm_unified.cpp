// Unified arm application.
//
// One firmware owns CAN1 and the six DM motors. It starts with no torque
// command, waits for the VT13 F key, then follows or performs a controlled
// return to the fixed software zero. Only after that safe return has been
// confirmed by actual feedback and the drives have reported disabled is the
// VT13 G teach key accepted. G then enters the existing disabled teaching
// controller and saves a complete take to the two MC02 trajectory sectors.
#include "app_arm.h"
#include "arm_follow.hpp"
#include "arm_keys.hpp"
#include "arm_link.hpp"
#include "arm_observation.hpp"
#include "arm_teach.hpp"
#include "arm_status.hpp"
#include "teach3_optimized.hpp"
#include "dvc_ws2812.h"
#include "fdcan.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <cmath>
#include <cstring>

static_assert(arm_optimized_take3::kCount <= teach::kCapacity, "optimized path too large");
static_assert(arm_optimized_take3::kDuration <= 65535, "encoded duration overflows ms field");

volatile arm_follow::Report g_follow{};
volatile arm_follow::LinkDiagnostics g_follow_link{};
volatile arm_follow::Tuning g_follow_tuning = arm_follow::kDefaultTuning;
volatile uint32_t g_follow_request = 0;
volatile arm::View g_arm_view{};

volatile teach::Report g_teach{};
teach::Path g_teach_path{};
volatile uint32_t g_teach_request = 0;
// Z replay generation. 3 is the first new 53.39 s take; 0 means newest saved.
// This is debugger-tunable so a future take can be bound without a rebuild.
volatile uint32_t g_teach_replay_generation = 3;
// Test-build switch: 1 uses the precomputed 79 s local-time margin19 target
// embedded in teach3_optimized.hpp; 0 loads the original Flash generation.
volatile uint32_t g_teach_replay_optimized = 1;

// Debugger-visible supervisor state. The mode and sequence numbers are stable
// SWD ABI; see arm/UNIFIED.md.
struct ArmModeReport {
    uint32_t now, mode, teach_ready, teach_sequence, teach_manual;
    uint32_t follow_phase, follow_reason, teach_phase, teach_reason;
    uint32_t keys, last_keys, key_events;
    uint32_t home_target_ok, home_feedback_ok, home_stable_ms;
    uint32_t generation, saved, stop_mask;
    float home_error;
};
volatile ArmModeReport g_arm_mode{};

namespace {
using teach::kSectorBytes;

// Feedback tolerance for the F safe-return. The loaded arm has a repeatable
// ID3 home error around 0.043 rad; the approved limit is 0.06 rad (3.44 deg).
// The target check, feedback age, stable time and all-off verification are
// unchanged.
constexpr float kSafeHomeToleranceRad = 0.06f;
constexpr float kSafeHomeTargetToleranceRad = 0.001f;
constexpr uint32_t kSafeHomeStableMs = 300;
constexpr uint32_t kStopFeedbackAgeMs = 30;
constexpr uint32_t kStopStableMs = 50;

enum class Mode : uint32_t { Idle = 0, Follow = 1, SafeHome = 2, Stopping = 3, Teach = 4, BootSafe = 5 };
enum class TeachSeq : uint32_t {
    Off = 0, Entry, WaitFree, WaitQuiet, WaitArmed, Active, WaitFinish, WaitSave,
    Saving, Ready, Manual, Blocked, PlaybackLoad, PlaybackWait, Playback
};

arm_link::Receiver link;
arm_follow::Controller follow_ctl;
teach::Controller teach_ctl(g_teach_path);

Mode mode_ = Mode::BootSafe;
TeachSeq teach_seq_ = TeachSeq::Off;
bool teach_ready_ = false;
bool teach_manual_ = false;
bool teach_start_pending_ = false;
bool teach_stop_pending_ = false;
uint32_t follow_cmd_ = 0;

bool keys_baseline_ = false;
uint32_t last_link_frames_ = 0;
uint8_t last_keys_ = 0;
uint32_t key_events_ = 0;

uint32_t safe_home_stable_since_ = 0;
bool home_target_ok_ = false;
bool home_feedback_ok_ = false;
float home_error_ = 0.0f;
bool safe_stop_success_ = false;
bool safe_home_handover_ = false;

// Stopping is deliberately owned by this file, not by the Follow controller's
// retry loop. We send every disable and every verification query explicitly so
// the final "all drives disabled" decision is made from fresh CAN feedback.
uint32_t stop_seen_ms_[arm_follow::kAxes]{};
uint8_t stop_state_[arm_follow::kAxes]{};
uint8_t stop_raw_ok_[arm_follow::kAxes]{};
uint32_t stop_all_off_since_ = 0;
uint32_t stop_tx_ms_ = 0;
uint8_t stop_node_ = 0;
bool stop_queries_ = false;

alignas(32) uint8_t rx[512];
volatile bool uart_error = false;
uint32_t cursor = 0;
uint32_t uart_bytes_ = 0, uart_errors_ = 0, poll_gaps_ = 0;
uint32_t can_lost_ = 0;
uint32_t can_frames_ = 0, can_last_id_ = 0, can_last_ms_ = 0;
uint32_t teach_pending_ = 0;
uint32_t last_led_ = 0xffffffffu;
uint32_t last_teach_step_ = 0;
uint32_t last_can_recover_ = 0;
bool boot_f_pending_ = false;

class Flash {
public:
    bool available() const
    {
        return *reinterpret_cast<volatile uint16_t*>(FLASH_SIZE_DATA_REGISTER) == 1024;
    }
    const uint8_t* data(unsigned slot) const
    {
        return reinterpret_cast<const uint8_t*>(0x080c0000u + slot * kSectorBytes);
    }
    bool begin()
    {
        if (HAL_FLASH_Unlock() != HAL_OK) return false;
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK1);
        return true;
    }
    bool erase(unsigned slot)
    {
        if (slot > 1) return false;
        FLASH_EraseInitTypeDef e{};
        e.TypeErase = FLASH_TYPEERASE_SECTORS;
        e.Banks = FLASH_BANK_1;
        e.Sector = FLASH_SECTOR_6 + slot;
        e.NbSectors = 1;
        e.VoltageRange = FLASH_VOLTAGE_RANGE_3;
        uint32_t error;
        return HAL_FLASHEx_Erase(&e, &error) == HAL_OK;
    }
    bool write(unsigned slot, uint32_t offset, const void* src, uint32_t length)
    {
        if (slot > 1 || offset % 32 || offset > kSectorBytes || length > kSectorBytes - offset)
            return false;
        auto p = static_cast<const uint8_t*>(src);
        for (uint32_t n = 0; n < length; n += 32) {
            alignas(32) uint32_t word[8];
            std::memset(word, 0xff, 32);
            std::memcpy(word, p + n, length - n < 32 ? length - n : 32);
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                    reinterpret_cast<uint32_t>(data(slot) + offset + n),
                    reinterpret_cast<uint32_t>(word)) != HAL_OK) return false;
        }
        return true;
    }
    bool end()
    {
        const bool ok = HAL_FLASH_Lock() == HAL_OK;
        SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(0x080c0000u), 2 * kSectorBytes);
        return ok;
    }
};

void showLed(uint32_t rgb)
{
    if (rgb == last_led_) return;
    last_led_ = rgb;
    ws2812_write_rgb(static_cast<uint8_t>(rgb >> 16), static_cast<uint8_t>(rgb >> 8),
                     static_cast<uint8_t>(rgb));
}

bool recoverCan1()
{
    // Cold-start protection: if MC02 is powered before the motor drivers/CAN
    // transceivers, its query stream has no ACK and FDCAN can go bus-off. The
    // legacy Follow image recovered this in Observe; BootSafe needs the same
    // recovery or the arm can wait forever for feedback and F is ignored.
    if (HAL_FDCAN_DeInit(&hfdcan1) != HAL_OK) return false;
    hfdcan1.Init.AutoRetransmission = DISABLE;
    hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) return false;
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK) return false;
    return HAL_FDCAN_Start(&hfdcan1) == HAL_OK;
}

bool sendRawFrame(const arm_follow::Frame& f, bool tracked)
{
    FDCAN_TxHeaderTypeDef h{};
    h.Identifier = f.id;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = f.dlc == 4 ? FDCAN_DLC_BYTES_4 : FDCAN_DLC_BYTES_8;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    uint8_t data[8];
    std::memcpy(data, f.data, sizeof(data));
    const auto result = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, data);
    if (result == HAL_OK) {
        if (tracked) teach_pending_ = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
        return true;
    }
    if (tracked) teach_pending_ = 0;
    return false;
}

bool sendFollowFrame(const arm_follow::Frame& f)
{
    return sendRawFrame(f, false);
}

void startRx()
{
    cursor = 0;
    SCB_CleanInvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(rx), sizeof(rx));
    if (HAL_UART_Receive_DMA(&huart10, rx, sizeof(rx)) != HAL_OK) { uart_error = true; }
}

void pollUart(uint32_t now, uint32_t elapsed)
{
    if (uart_error) {
        ++uart_errors_;
        link.disconnect();
        uart_error = false;
        if (HAL_UART_AbortReceive(&huart10) == HAL_OK) startRx();
        else uart_error = true;
    } else {
        const uint32_t end = (sizeof(rx) - __HAL_DMA_GET_COUNTER(huart10.hdmarx)) % sizeof(rx);
        // 512 B at 115200 8N1 wraps in 44.4 ms. Drop ambiguous data early.
        if (elapsed >= 30) {
            ++poll_gaps_;
            cursor = end;
            link.disconnect();
        }
        if (cursor != end) {
            SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(rx), sizeof(rx));
            while (cursor != end) {
                link.feed(rx[cursor], now);
                ++uart_bytes_;
                cursor = (cursor + 1) % sizeof(rx);
            }
        }
    }
}

arm_follow::Source followSource()
{
    arm_follow::Source src{};
    for (unsigned ch = 0; ch < arm_follow::kAxes; ++ch) src.q[ch] = link.sample.q[ch];
    src.serial = link.frames_0302 + link.frames_0311;
    src.source_ms = link.sample.source_ms;
    src.online = link.sample.online;
    src.flags = link.sample.flags;
    // The legacy source bit 7 reset is intentionally not exposed to the Follow
    // controller in this firmware; F is the only safe enable/stop authority.
    src.keys = static_cast<uint8_t>(link.sample.keys & ~arm_follow::kResetKeyMask);
    src.fresh = link.transport_fresh(HAL_GetTick());
    return src;
}

void copyFollowReport()
{
    const auto& diag = follow_ctl.linkDiagnostics();
    std::memcpy(const_cast<arm_follow::LinkDiagnostics*>(&g_follow_link), &diag, sizeof(diag));
    const auto& report = follow_ctl.report();
    std::memcpy(const_cast<arm_follow::Report*>(&g_follow), &report, sizeof(report));
}

void copyTeachReport()
{
    std::memcpy(const_cast<teach::Report*>(&g_teach), &teach_ctl.r, sizeof(g_teach));
}

void publishView(uint32_t now)
{
    auto& v = g_arm_view;
    v.now_ms = now;
    v.uart_bytes = uart_bytes_;
    v.uart_errors = uart_errors_;
    v.poll_gaps = poll_gaps_;
    v.frames_0302 = link.frames_0302;
    v.frames_0311 = link.frames_0311;
    v.rejected = link.rejected;
    v.stale = link.stale;
    v.invalid = link.invalid;
    v.transport_fresh = link.transport_fresh(now) ? 1u : 0u;
    v.source_fresh = link.fresh(now) ? 1u : 0u;
    v.source_ms = link.sample.source_ms;
    v.online = link.sample.online;
    v.flags = link.sample.flags;
    for (unsigned ch = 0; ch < 6; ++ch) {
        v.q_by_id[arm::node_by_channel[ch] - 1] = link.sample.q[ch];
    }
    v.can.frames = can_frames_;
    v.can.lost = can_lost_;
    v.can.psr = FDCAN1->PSR;
    v.can.ecr = FDCAN1->ECR;
    v.can.cccr = FDCAN1->CCCR;
}

void publishMode(uint32_t now)
{
    auto& m = g_arm_mode;
    m.now = now;
    m.mode = static_cast<uint32_t>(mode_);
    m.teach_ready = teach_ready_ ? 1u : 0u;
    m.teach_sequence = static_cast<uint32_t>(teach_seq_);
    m.teach_manual = teach_manual_ ? 1u : 0u;
    m.follow_phase = follow_ctl.report().phase;
    m.follow_reason = follow_ctl.report().reason;
    m.teach_phase = teach_ctl.r.phase;
    m.teach_reason = teach_ctl.r.reason;
    m.keys = link.vt13_keys;
    m.last_keys = last_keys_;
    m.key_events = key_events_;
    m.home_target_ok = home_target_ok_ ? 1u : 0u;
    m.home_feedback_ok = home_feedback_ok_ ? 1u : 0u;
    m.home_stable_ms = safe_home_stable_since_ ? (now - safe_home_stable_since_) : 0u;
    m.generation = teach_ctl.r.generation;
    m.saved = teach_ctl.r.count ? 1u : 0u;
    uint32_t stop_mask = 0;
    for (unsigned i = 0; i < arm_follow::kAxes; ++i) {
        if (stop_state_[i] == 0 && stop_seen_ms_[i] && now - stop_seen_ms_[i] <= kStopFeedbackAgeMs)
            stop_mask |= 1u << i;
    }
    m.stop_mask = stop_mask;
    m.home_error = home_error_;
    copyFollowReport();
    copyTeachReport();
}

void drainCan(uint32_t now)
{
    const bool lost_flag = __HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
    if (lost_flag) {
        ++can_lost_;
        __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
    }
    for (unsigned n = 0; n < 16 && HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0); ++n) {
        FDCAN_RxHeaderTypeDef h{};
        uint8_t d[64];
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &h, d) != HAL_OK) break;
        ++can_frames_;
        can_last_id_ = h.Identifier;
        can_last_ms_ = now;
        g_arm_view.can.record(h.Identifier, h.IdType == FDCAN_EXTENDED_ID, h.DataLength, d, now);
        if (h.IdType == FDCAN_STANDARD_ID && h.RxFrameType == FDCAN_DATA_FRAME &&
            h.FDFormat == FDCAN_CLASSIC_CAN) {
            if (mode_ == Mode::Teach) {
                teach_ctl.rx(now, h.Identifier, h.DataLength, d);
            } else if (mode_ == Mode::Stopping || mode_ == Mode::BootSafe) {
                const unsigned node = d[0] & 0x0fu;
                if (h.DataLength == FDCAN_DLC_BYTES_8 && node >= 1 && node <= arm_follow::kAxes &&
                    h.Identifier == (node == 4 ? 0x12u : 0u)) {
                    stop_state_[node - 1] = static_cast<uint8_t>(d[0] >> 4);
                    const uint16_t raw = static_cast<uint16_t>((d[1] << 8) | d[2]);
                    stop_raw_ok_[node - 1] = (raw >= 256u && raw <= 65279u) ? 1u : 0u;
                    stop_seen_ms_[node - 1] = now;
                }
            } else if (mode_ == Mode::Follow || mode_ == Mode::SafeHome) {
                follow_ctl.rx(now, h.Identifier, h.DataLength, d);
            }
        }
    }
}

bool sendStopDisable(unsigned node)
{
    arm_follow::Frame f = arm_follow::commandFrame(node + 1, false);
    sendRawFrame(f, false);
    return true;
}

bool sendStopQuery(unsigned node)
{
    arm_follow::Frame f = arm_follow::queryFrame(node + 1);
    sendRawFrame(f, false);
    return true;
}

bool allStopOff(uint32_t now)
{
    for (unsigned i = 0; i < arm_follow::kAxes; ++i) {
        if (!stop_seen_ms_[i] || now - stop_seen_ms_[i] > kStopFeedbackAgeMs ||
            stop_state_[i] != 0 || !stop_raw_ok_[i]) {
            return false;
        }
    }
    return true;
}

void resetStopping()
{
    for (unsigned i = 0; i < arm_follow::kAxes; ++i) {
        stop_seen_ms_[i] = 0;
        stop_state_[i] = 0xff;
        stop_raw_ok_[i] = 0;
    }
    stop_all_off_since_ = 0;
    stop_tx_ms_ = 0;
    stop_node_ = 0;
    stop_queries_ = false;
}

void enterStopping(bool safe_success)
{
    safe_stop_success_ = safe_success;
    safe_home_handover_ = false;
    mode_ = Mode::Stopping;
    follow_cmd_ = 0;
    resetStopping();
}

void updateSafeHomeCheck(uint32_t now)
{
    const auto& r = follow_ctl.report();
    home_target_ok_ = true;
    home_feedback_ok_ = true;
    home_error_ = 0.0f;
    for (unsigned i = 0; i < arm_follow::kAxes; ++i) {
        const float target = arm_follow::kFixedInitialRad[i];
        if (std::fabs(r.q_target[i] - target) > kSafeHomeTargetToleranceRad) home_target_ok_ = false;
        const float error = std::fabs(r.q_pos[i] - target);
        if (error > home_error_) home_error_ = error;
        if (r.motor_state[i] != 1 || r.motor_age[i] > 20u || error > kSafeHomeToleranceRad)
            home_feedback_ok_ = false;
    }
    const bool in_home = r.phase == arm_follow::Home || r.phase == arm_follow::Hold;
    if (home_target_ok_ && home_feedback_ok_ && in_home) {
        if (!safe_home_stable_since_) safe_home_stable_since_ = now;
        if (now - safe_home_stable_since_ >= kSafeHomeStableMs) {
            enterStopping(true);
        }
    } else {
        safe_home_stable_since_ = 0;
    }
}

void enterHandoverSafeHome(uint32_t now)
{
    // The Teach controller was driving the six motors. Stop stepping it, then
    // let Follow report enabled axes as adopted at their measured pose. The
    // regular SafeHome code sends HOME only after that adoption is complete.
    teach_pending_ = 0;
    g_follow_request = 0;
    g_teach_request = 0;
    teach_ready_ = false;
    follow_cmd_ = 0;
    home_target_ok_ = false;
    home_feedback_ok_ = false;
    home_error_ = 0.0f;
    safe_home_stable_since_ = 0;
    safe_stop_success_ = false;
    follow_ctl.reset(now);
    follow_ctl.adoptImmediately(now);
    safe_home_handover_ = true;
    mode_ = Mode::SafeHome;
}

bool teachCanRetry()
{
    const auto& r = teach_ctl.r;
    const uint32_t ecr = FDCAN1->ECR;
    if (FDCAN1->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP)) return false;
    if ((ecr & 0xffu) >= 96u || ((ecr >> 8) & 0x7fu) >= 96u) return false;
    if (r.fresh != teach::kAll) return false;
    for (unsigned i = 0; i < arm_follow::kAxes; ++i) {
        if (r.state[i] != 0 || r.temp[i] >= 80 || r.raw[i] < 256 || r.raw[i] > 65279)
            return false;
    }
    return true;
}

void handleF(uint32_t now)
{
    switch (mode_) {
    case Mode::Idle:
        // Enabling torque always starts from the manual F key. Re-entering
        // Follow invalidates the previous Teach unlock until another feedback
        // verified safe return.
        teach_ready_ = false;
        mode_ = Mode::Follow;
        safe_home_handover_ = false;
        follow_ctl.reset(now);
        follow_cmd_ = 0;
        g_follow_request = 0;
        break;

    case Mode::Follow: {
        const auto& r = follow_ctl.report();
        if (r.phase == arm_follow::Observe) {
            // F was pressed while the startup/feedback preflight was still
            // waiting. Cancel without enabling; this is not a safe-return
            // confirmation.
            mode_ = Mode::Idle;
            follow_cmd_ = 0;
            break;
        }
        if ((r.phase == arm_follow::Hold || r.phase == arm_follow::Follow) &&
            follow_ctl.linkDiagnostics().home_ready) {
            home_target_ok_ = false;
            home_feedback_ok_ = false;
            home_error_ = 0.0f;
            safe_home_stable_since_ = 0;
            safe_stop_success_ = false;
            safe_home_handover_ = false;
            mode_ = Mode::SafeHome;
            follow_cmd_ = arm_follow::kHomeKey;
        }
        // During Enable/Home the command is intentionally ignored; the
        // operator must let the state settle and press F again.
        break;
    }

    case Mode::Teach: {
        if (teach_ctl.r.phase == teach::Fault) {
            // A latched Teach fault can be cleared by F only after the
            // hardware conditions have actually cleared. The same F press
            // then starts the normal Follow preflight, so a second F performs
            // the safe return. No torque is enabled here.
            if (teachCanRetry()) {
                teach_ctl.clearFault();
                teach_pending_ = 0;
                teach_manual_ = false;
                teach_start_pending_ = false;
                teach_stop_pending_ = false;
                teach_seq_ = TeachSeq::Off;
                teach_ready_ = false;
                g_teach_request = 0;
                safe_home_handover_ = false;
                follow_cmd_ = 0;
                g_follow_request = 0;
                mode_ = Mode::Follow;
                follow_ctl.reset(now);
            }
            break;
        }
        if (teach_ctl.r.phase >= teach::Enabling && teach_ctl.r.phase <= teach::Hold) {
            enterHandoverSafeHome(now);
            break;
        }
        const bool playback_prep = teach_seq_ == TeachSeq::PlaybackLoad ||
                                   teach_seq_ == TeachSeq::PlaybackWait ||
                                   teach_seq_ == TeachSeq::Playback;
        const bool safe_due_to_phase = teach_ctl.r.phase == teach::Idle ||
                                       teach_ctl.r.phase == teach::Free ||
                                       teach_ctl.r.phase == teach::Ready;
        if (playback_prep && safe_due_to_phase) {
            // F during Z loading/alignment, before any torque is commanded,
            // cancels the pending fixed action instead of letting it start.
            mode_ = Mode::Idle;
            teach_seq_ = TeachSeq::Off;
            teach_manual_ = false;
            teach_start_pending_ = false;
            teach_stop_pending_ = false;
            teach_pending_ = 0;
            teach_ctl.setLoadGeneration(0);
            break;
        }
        const bool safe_sequence = teach_seq_ == TeachSeq::Ready ||
                                   teach_seq_ == TeachSeq::Off ||
                                   teach_seq_ == TeachSeq::Manual;
        if (safe_due_to_phase && safe_sequence) {
            mode_ = Mode::Idle;
            teach_seq_ = TeachSeq::Off;
            teach_manual_ = false;
            teach_start_pending_ = false;
            teach_stop_pending_ = false;
            teach_pending_ = 0;
            // The arm is already disabled here, so a new G take is still safe.
            // F enabling Follow below always clears teach_ready until another
            // feedback-verified F return.
        }
        break;
    }

    case Mode::SafeHome:
    case Mode::Stopping:
        break;

    case Mode::BootSafe:
        // Power-up is an explicit F press too. Remember it if the motor/CAN
        // handshake is still settling; once all drives are confirmed off the
        // normal F handler consumes it. Repeated early presses stay latched,
        // so pressing F while waiting for BootSafe cannot cancel itself out.
        boot_f_pending_ = true;
        break;
    }
}

void handleG(uint32_t now)
{
    if (mode_ == Mode::Idle) {
        if (!teach_ready_) return;
        // Idle means the arm passed an explicit verified disable (boot safe
        // or the F safe return). Re-enter the Teach controller through its
        // resume path so its stale step clock and feedback freshness are
        // re-established without sending torque-bearing commands.
        if (teach_ctl.r.phase == teach::Fault) return;
        mode_ = Mode::Teach;
        teach_manual_ = false;
        teach_pending_ = 0;
        teach_ctl.resume(now);
        teach_seq_ = TeachSeq::WaitFree;
        teach_start_pending_ = false;
        teach_stop_pending_ = false;
        g_teach_request = 0;
        return;
    }
    if (mode_ == Mode::Teach && !teach_manual_) {
        if (teach_seq_ == TeachSeq::Active) teach_stop_pending_ = true;
        else if (teach_seq_ == TeachSeq::Ready) teach_start_pending_ = true;
    }
}

void loadOptimizedTake3()
{
    g_teach_path.clear();
    for (unsigned n = 0; n < arm_optimized_take3::kCount; ++n) {
        const uint16_t label = static_cast<uint16_t>(n * arm_optimized_take3::kRowLabelStep);
        for (unsigned i = 0; i < arm_follow::kAxes; ++i) {
            g_teach_path.rows[n].axis[i].ms = label;
            g_teach_path.rows[n].axis[i].raw = arm_optimized_take3::kTargetRaw[n][i];
        }
    }
    g_teach_path.count = arm_optimized_take3::kCount;
    g_teach_path.duration = arm_optimized_take3::kDuration;
    g_teach_path.stretch = arm_optimized_take3::kStretch;
}

void handleZ(uint32_t now)
{
    if (mode_ != Mode::Idle || !teach_ready_ || teach_ctl.r.phase == teach::Fault)
        return;
    // Z is a locked fixed action, not "latest". The default generation is 3,
    // the first new 53.39 s take; teaching a second take does not move it.
    mode_ = Mode::Teach;
    teach_manual_ = false;
    teach_pending_ = 0;
    teach_start_pending_ = false;
    teach_stop_pending_ = false;
    g_teach_request = 0;
    // The embedded optimized table is always the original take3. If a debug
    // Shift had been left set from an earlier Teach session, clear it so Z
    // cannot silently add the ID3/ID5 offset to this fixed action.
    teach_ctl.r.shifted = 0;
    if (g_teach_replay_optimized) {
        // The optimized take3 table already carries the locally time-warped
        // target; no Flash load is needed.
        loadOptimizedTake3();
        teach_ctl.setLoadGeneration(0);
        teach_ctl.r.generation = g_teach_replay_generation;
        teach_ctl.resume(now);
        teach_seq_ = TeachSeq::PlaybackWait;
    } else {
        g_teach_path.clear();
        teach_ctl.setLoadGeneration(g_teach_replay_generation);
        teach_ctl.resume(now);
        teach_seq_ = TeachSeq::PlaybackLoad;
    }
}

void handleNewSource(uint32_t now)
{
    // VT13 F/G/Z arrive in their own key frame, independent of the six-axis
    // source. The first frame only establishes the baseline so a key already
    // held at boot cannot fire.
    if (!link.key_frames) return;
    if (!keys_baseline_) {
        keys_baseline_ = true;
        last_link_frames_ = link.key_frames;
        last_keys_ = link.vt13_keys;
        return;
    }
    if (link.key_frames == last_link_frames_) return;
    last_link_frames_ = link.key_frames;
    const uint8_t keys = link.vt13_keys;
    const uint8_t rising = static_cast<uint8_t>(keys & ~last_keys_);
    last_keys_ = keys;
    if (rising & arm_keys::kVT13F) { ++key_events_; handleF(now); }
    if (rising & arm_keys::kVT13G) { ++key_events_; handleG(now); }
    if (rising & arm_keys::kVT13Z) { ++key_events_; handleZ(now); }
}

arm_follow::Tuning followTuning()
{
    arm_follow::Tuning tuning;
    std::memcpy(&tuning, const_cast<const arm_follow::Tuning*>(&g_follow_tuning),
                sizeof(tuning));
    return tuning;
}

void stepFollow(uint32_t now, bool allow_debugger, bool ignore_source = false)
{
    const auto follow_phase = follow_ctl.report().phase;
    if ((follow_phase == arm_follow::Observe || follow_phase == arm_follow::Home) &&
        (FDCAN1->PSR & FDCAN_PSR_BO) && now - last_can_recover_ >= 500u) {
        last_can_recover_ = now;
        (void)recoverCan1();
    }
    // SafeHome consumes its own one-shot command and never accepts an external
    // SWD request. Follow mode consumes its own command first, then the legacy
    // debugger request.
    uint32_t req = follow_cmd_;
    follow_cmd_ = 0;
    if (!req && allow_debugger) {
        req = g_follow_request;
        if (req) g_follow_request = 0;
    }
    const uint32_t ecr = FDCAN1->ECR;
    const bool bus_ok = !(FDCAN1->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP)) &&
                        (ecr & 0xffu) < 96u && ((ecr >> 8) & 0x7fu) < 96u;
    const bool tx_ready = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0;
    const auto tuning = followTuning();
    arm_follow::Source source{};
    if (!ignore_source) source = followSource();
    const auto action = follow_ctl.step(now, source, bus_ok, tx_ready, req, tuning);
    if (action.type != arm_follow::NoAction && !sendFollowFrame(action.frame))
        follow_ctl.txFailed(now);
}

void pollFollow(uint32_t now)
{
    stepFollow(now, true);
    copyFollowReport();
    if (follow_ctl.report().phase == arm_follow::Fault) {
        enterStopping(false);
    }
}

void pollSafeHome(uint32_t now)
{
    // Also consumes follow_cmd_=kHomeKey once. During a hand-over from Teach,
    // the source is deliberately ignored so Follow adopts the enabled axes and
    // enters Hold instead of following the operator's controller.
    stepFollow(now, false, safe_home_handover_);
    copyFollowReport();
    const auto phase = follow_ctl.report().phase;
    if (phase == arm_follow::Fault) {
        enterStopping(false);
        return;
    }
    if (safe_home_handover_) {
        if ((phase == arm_follow::Hold || phase == arm_follow::Follow) &&
            follow_ctl.linkDiagnostics().home_ready) {
            follow_cmd_ = arm_follow::kHomeKey;
            safe_home_handover_ = false;
        }
        return;
    }
    updateSafeHomeCheck(now);
}

bool serviceStopTakeover(uint32_t now)
{
    if (now != stop_tx_ms_) {
        stop_tx_ms_ = now;
        const unsigned node = stop_node_;
        if (!stop_queries_) {
            sendStopDisable(node);
        } else {
            sendStopQuery(node);
        }
        stop_node_ = static_cast<uint8_t>((node + 1) % arm_follow::kAxes);
        if (stop_node_ == 0) stop_queries_ = !stop_queries_;
    }

    if (allStopOff(now)) {
        if (!stop_all_off_since_) stop_all_off_since_ = now;
        if (now - stop_all_off_since_ >= kStopStableMs) return true;
    } else {
        stop_all_off_since_ = 0;
    }
    return false;
}

void pollBootSafe(uint32_t now)
{
    if ((FDCAN1->PSR & FDCAN_PSR_BO) && now - last_can_recover_ >= 500u) {
        last_can_recover_ = now;
        if (recoverCan1()) resetStopping();
    }
    if (serviceStopTakeover(now)) {
        mode_ = Mode::Idle;
        teach_ready_ = false;
        teach_seq_ = TeachSeq::Off;
        teach_manual_ = false;
        safe_stop_success_ = false;
        if (boot_f_pending_) {
            boot_f_pending_ = false;
            handleF(now);
        }
    }
}

void pollStopping(uint32_t now)
{
    if (serviceStopTakeover(now)) {
        if (safe_stop_success_) teach_ready_ = true;
        mode_ = Mode::Idle;
        teach_seq_ = TeachSeq::Off;
        teach_manual_ = false;
        safe_stop_success_ = false;
        g_follow_request = 0;
        follow_cmd_ = 0;
        follow_ctl.reset(now); // do not leave the old active image in g_follow
    }
}

uint32_t teachAutoAdvance(uint32_t now)
{
    (void)now;
    uint32_t cmd = 0;
    auto& r = teach_ctl.r;
    switch (teach_seq_) {
    case TeachSeq::Entry:
        if (r.phase == teach::Idle) {
            cmd = teach::Release;
            teach_seq_ = TeachSeq::WaitFree;
        } else if (r.phase == teach::Free || r.phase == teach::Ready) {
            teach_seq_ = TeachSeq::WaitQuiet;
        } else if (r.phase == teach::Fault) {
            teach_seq_ = TeachSeq::Blocked;
        } else {
            teach_seq_ = TeachSeq::Blocked;
        }
        break;
    case TeachSeq::WaitFree:
        if (r.phase == teach::Fault) teach_seq_ = TeachSeq::Blocked;
        else if (r.phase == teach::Free || r.phase == teach::Ready)
            teach_seq_ = TeachSeq::WaitQuiet;
        break;
    case TeachSeq::WaitQuiet:
        if (r.phase == teach::Fault) {
            teach_seq_ = TeachSeq::Blocked;
        } else if ((r.phase == teach::Free || r.phase == teach::Ready) && r.quiet == teach::kAll) {
            cmd = teach::Record;
            teach_seq_ = TeachSeq::WaitArmed;
        }
        break;
    case TeachSeq::WaitArmed:
        if (r.phase == teach::Fault) teach_seq_ = TeachSeq::Blocked;
        else if (r.phase == teach::Armed || r.phase == teach::Recording)
            teach_seq_ = TeachSeq::Active;
        else if (r.phase == teach::Free || r.phase == teach::Ready)
            teach_seq_ = TeachSeq::WaitQuiet;
        break;
    case TeachSeq::Active:
        if (r.phase == teach::Fault) {
            teach_seq_ = TeachSeq::Blocked;
        } else if (r.phase == teach::Ready) {
            teach_seq_ = TeachSeq::WaitSave; // auto-stop at maximum length
        } else if (teach_stop_pending_) {
            if (r.phase == teach::Armed || r.phase == teach::Recording) {
                cmd = teach::Finish;
                teach_seq_ = TeachSeq::WaitFinish;
            }
            teach_stop_pending_ = false;
        }
        break;
    case TeachSeq::WaitFinish:
        if (r.phase == teach::Fault) teach_seq_ = TeachSeq::Blocked;
        else if (r.phase == teach::Ready) teach_seq_ = TeachSeq::WaitSave;
        else if (r.phase == teach::Free) teach_seq_ = TeachSeq::Ready; // too short, no data
        break;
    case TeachSeq::WaitSave:
        if (r.phase == teach::Fault) teach_seq_ = TeachSeq::Blocked;
        else if (r.phase == teach::Ready) {
            if (r.quiet == teach::kAll) {
                cmd = teach::Save;
                teach_seq_ = TeachSeq::Saving;
            }
        } else if (r.phase == teach::Free) {
            teach_seq_ = TeachSeq::Ready;
        }
        break;
    case TeachSeq::Saving:
        if (r.phase == teach::Fault) teach_seq_ = TeachSeq::Blocked;
        else if (r.phase == teach::Ready) teach_seq_ = TeachSeq::Ready;
        break;
    case TeachSeq::Ready:
        if (teach_start_pending_) {
            if (r.phase == teach::Idle) teach_seq_ = TeachSeq::Entry;
            else if (r.phase == teach::Free || r.phase == teach::Ready)
                teach_seq_ = TeachSeq::WaitQuiet;
            else if (r.phase == teach::Fault) teach_seq_ = TeachSeq::Blocked;
            else teach_seq_ = TeachSeq::Blocked;
            teach_start_pending_ = false;
        }
        break;
    case TeachSeq::PlaybackLoad:
        if (r.phase == teach::Fault) teach_seq_ = TeachSeq::Blocked;
        else if (r.phase == teach::Free) {
            if (r.quiet == teach::kAll) {
                cmd = teach::Load;
                teach_seq_ = TeachSeq::PlaybackWait;
            }
        } else if (r.phase == teach::Ready) {
            teach_seq_ = TeachSeq::Off; // path was not emptied before resume
        }
        break;
    case TeachSeq::PlaybackWait:
        if (r.phase == teach::Fault) teach_seq_ = TeachSeq::Blocked;
        else if (r.phase == teach::Free) teach_seq_ = TeachSeq::Off; // load failed/rejected
        else if (r.phase == teach::Ready && r.quiet == teach::kAll) {
            cmd = teach::Play;
            teach_seq_ = TeachSeq::Playback;
        }
        break;
    case TeachSeq::Playback:
        if (r.phase == teach::Fault) teach_seq_ = TeachSeq::Blocked;
        // Once Play is accepted the Teach controller leaves Ready. Still seeing
        // Ready means OffStart/Moving/BadRequest refused to start it.
        else if (r.phase == teach::Ready) teach_seq_ = TeachSeq::Off;
        // Playing ends in Hold with torque. F hands over to Follow safe-home.
        break;
    case TeachSeq::Manual:
    case TeachSeq::Blocked:
    case TeachSeq::Off:
        break;
    }
    return cmd;
}

bool pollTeach(uint32_t now)
{
    // Retire the previous Teach transmit. The legacy Teach path fails closed if
    // a control frame did not leave the FDCAN FIFO.
    if (teach_pending_) {
        if (HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, teach_pending_)) {
            HAL_FDCAN_AbortTxRequest(&hfdcan1, teach_pending_);
            teach_ctl.fail(teach::Tx);
        } else if (!(FDCAN1->TXBTO & teach_pending_)) {
            teach_ctl.fail(teach::Tx);
        }
        teach_pending_ = 0;
    }

    uint32_t cmd = 0;
    if (teach_manual_) {
        if (g_teach_request) {
            cmd = g_teach_request;
            g_teach_request = 0;
        }
    } else if (g_teach_request) {
        cmd = g_teach_request;
        g_teach_request = 0;
        teach_manual_ = true;
        teach_seq_ = TeachSeq::Manual;
    } else {
        cmd = teachAutoAdvance(now);
    }

    const uint32_t ecr = FDCAN1->ECR;
    const bool bus_ok = !(FDCAN1->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP)) &&
                        (ecr & 0xffu) < 96u && ((ecr >> 8) & 0x7fu) < 96u;
    const bool tx_ready = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0;
    const auto action = teach_ctl.step(now, cmd, bus_ok, tx_ready);
    if (action.type != arm_follow::NoAction) {
        if (tx_ready) {
            sendRawFrame(action.frame, true);
        } else {
            teach_ctl.fail(teach::Tx);
        }
    }

    bool blocked = false;
    if (teach_ctl.r.phase == teach::Storage) {
        Flash flash;
        teach_ctl.storage(flash);
        const uint32_t after = HAL_GetTick();
        teach_ctl.resume(after);
        last_teach_step_ = after;
        blocked = true;
    }
    copyTeachReport();
    return blocked;
}

void handleFaultInFollow()
{
    if (mode_ == Mode::Follow && follow_ctl.report().phase == arm_follow::Fault) {
        enterStopping(false);
    }
}

void updateLed()
{
    uint32_t rgb = 0x000018;
    if (mode_ == Mode::Idle) {
        rgb = teach_ready_ ? 0x004014u : 0x000020u;
    } else if (mode_ == Mode::Follow) {
        switch (follow_ctl.report().phase) {
        case arm_follow::Observe: rgb = 0x303000u; break;
        case arm_follow::Enable: rgb = 0x302000u; break;
        case arm_follow::Hold: rgb = 0x002030u; break;
        case arm_follow::Follow: rgb = 0x004000u; break;
        case arm_follow::Home: rgb = 0x402000u; break;
        default: rgb = 0x400000u; break;
        }
    } else if (mode_ == Mode::SafeHome) {
        rgb = 0x402000u;
    } else if (mode_ == Mode::Stopping) {
        rgb = 0x400000u;
    } else if (mode_ == Mode::BootSafe) {
        rgb = 0x001020u;
    } else {
        switch (teach_seq_) {
        case TeachSeq::WaitFree:
        case TeachSeq::WaitQuiet:
        case TeachSeq::WaitArmed: rgb = 0x303000u; break;
        case TeachSeq::Active:
            rgb = teach_ctl.r.phase == teach::Recording ? 0x400000u : 0x203000u;
            break;
        case TeachSeq::WaitFinish:
        case TeachSeq::WaitSave:
        case TeachSeq::Saving: rgb = 0x301030u; break;
        case TeachSeq::Ready: rgb = 0x004014u; break;
        case TeachSeq::PlaybackLoad:
        case TeachSeq::PlaybackWait: rgb = 0x303000u; break;
        case TeachSeq::Playback:
            rgb = teach_ctl.r.phase == teach::Hold ? 0x002030u : 0x004000u;
            break;
        case TeachSeq::Manual: rgb = 0x003030u; break;
        case TeachSeq::Blocked: rgb = 0x500000u; break;
        default: rgb = 0x000040u; break;
        }
    }
    showLed(rgb);
}

bool poll(uint32_t now, uint32_t elapsed)
{
    pollUart(now, elapsed);
    handleNewSource(now);
    drainCan(now);
    // The unified monitor uses its own LED colours, but still runs the
    // single-channel PB15/TIM12 boot melody from the legacy status module.
    arm_status::music_update(now);

    bool blocked = false;
    switch (mode_) {
    case Mode::Idle:
        break;
    case Mode::Follow:
        pollFollow(now);
        handleFaultInFollow();
        break;
    case Mode::SafeHome:
        pollSafeHome(now);
        break;
    case Mode::Stopping:
        pollStopping(now);
        break;
    case Mode::Teach:
        blocked = pollTeach(now);
        break;
    case Mode::BootSafe:
        pollBootSafe(now);
        break;
    }

    publishView(now);
    publishMode(now);
    updateLed();
    return blocked;
}
} // namespace

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* uart)
{
    if (uart == &huart10) uart_error = true;
}

extern "C" void Arm_Init(void)
{
    __HAL_RCC_DMA2_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);
    MX_USART10_UART_Init();
    if (huart10.Init.BaudRate != 115200) { Error_Handler(); }
    MX_FDCAN1_Init();
    hfdcan1.Init.AutoRetransmission = DISABLE;
    hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan1) != HAL_OK) Error_Handler();
}

extern "C" void ArmMonitor_Task(void const*)
{
    ws2812_init();
    arm_status::music_init(HAL_GetTick());
    // F adopts the measured six-axis pose and holds it; a second F performs
    // the feedback-verified return to the fixed software zero. The legacy
    // fixed-start gate is intentionally left enabled only in FOLLOW=1 images.
    follow_ctl.setFixedStartRequired(false);
    safe_home_handover_ = false;
    resetStopping();
    mode_ = Mode::BootSafe;
    teach_ready_ = false;
    teach_seq_ = TeachSeq::Off;
    teach_manual_ = false;
    TickType_t wake = xTaskGetTickCount();
    uint32_t last = HAL_GetTick();
    uint32_t previous = last;
    startRx();
    for (;;) {
        const uint32_t now = HAL_GetTick();
        if (now != last) {
            const uint32_t elapsed = now - previous;
            previous = now;
            last = now;
            const bool blocked = poll(now, elapsed);
            if (blocked) {
                // Keep `previous` at the pre-erase tick so the next poll sees
                // the long gap and discards any ambiguous wrapped UART bytes.
                last = HAL_GetTick();
                wake = xTaskGetTickCount();
            }
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    }
}
