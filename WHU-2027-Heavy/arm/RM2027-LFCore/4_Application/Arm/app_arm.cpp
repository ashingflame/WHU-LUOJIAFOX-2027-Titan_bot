#include "app_arm.h"
#if !defined(ARM_DM_QUERY) || defined(ARM_CALIBRATION)
#include "arm_status.hpp"
#endif
#include "arm_link.hpp"
#include "arm_observation.hpp"
#ifdef ARM_FOLLOW
#include "arm_follow.hpp"
#endif
#include "fdcan.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"

struct ArmMonitor {
    arm_link::Receiver link;
    uint32_t uart_bytes = 0, uart_errors = 0, poll_gaps = 0;
    uint32_t can_frames = 0, can_last_id = 0, can_last_ms = 0, can_lost = 0;
    bool source_fresh = false;
};
ArmMonitor g_arm_monitor;
volatile arm::View g_arm_view{};

#ifdef ARM_FOLLOW
static arm_follow::Controller follow_ctl;
static uint32_t follow_lost = 0;
static uint32_t last_can_recover = 0;
volatile arm_follow::Report g_follow{};
volatile arm_follow::LinkDiagnostics g_follow_link{};
volatile arm_follow::Tuning g_follow_tuning = arm_follow::kDefaultTuning;
volatile uint32_t g_follow_request = 0; // 0x53544F50 disables and latches
#endif

#ifdef ARM_DM_QUERY
#include "dm_query.hpp"
volatile dm_query::Survey g_dm{};
#ifdef ARM_CALIBRATION
#include "arm_calibration.hpp"
volatile cal::Report g_cal{};
static cal::Capture capture;
#endif
#endif

#ifdef ARM_TRACE
#include "arm_trace.hpp"
volatile arm_trace::Log g_trace{};
namespace {
arm_trace::Capture recorder;
uint32_t trace_pending=0;
void trace_poll(uint32_t now) {
    using namespace arm_trace;
    if (trace_pending && !HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1,trace_pending)) {
        if (!(FDCAN1->TXBTO & trace_pending)) recorder.fail(g_trace,Tx);
        trace_pending=0;
    }
    const unsigned node=recorder.step(g_trace, now, g_arm_view.can.psr & FDCAN_PSR_BO,
                                      g_arm_view.can.lost, trace_pending!=0);
    if (g_trace.state!=Recording && trace_pending) {
        HAL_FDCAN_AbortTxRequest(&hfdcan1,trace_pending);
        trace_pending=0;
    }
    if (!node) return;
    uint8_t data[4];
    if (!dm_query::make_request(node,data)) { recorder.fail(g_trace,Frame); return; }
    FDCAN_TxHeaderTypeDef h{};
    h.Identifier=dm_query::kStatusId;
    h.IdType=FDCAN_STANDARD_ID;
    h.TxFrameType=FDCAN_DATA_FRAME;
    h.DataLength=FDCAN_DLC_BYTES_4;
    h.FDFormat=FDCAN_CLASSIC_CAN;
    h.BitRateSwitch=FDCAN_BRS_OFF;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,&h,data)!=HAL_OK) {
        recorder.fail(g_trace,Tx); return;
    }
    trace_pending=HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
}
}
#endif

namespace {
#ifdef ARM_DM_QUERY
uint32_t pending = 0, sent_ms = 0;
unsigned requested = 0;
bool running = false;

// Single bounded survey per boot, only after an explicit debugger request.
// No automatic retransmission, command interface, parameter access or controls.
void survey(uint32_t now) {
    if (!running) {
#ifdef ARM_CALIBRATION
        if (g_cal.phase!=cal::Collecting || g_dm.done || g_dm.trigger!=dm_query::kStart) return;
#else
        if (g_dm.done || g_dm.trigger != dm_query::kStart) return;
#endif
        g_dm.trigger = 0;
        running = true;
    }
    if (pending) {
        if (HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, pending)) {
            if (now - sent_ms < 25) return;
            HAL_FDCAN_AbortTxRequest(&hfdcan1, pending);
            ++g_dm.tx_failed;
            g_dm.done = 2;
            running = false;
            return;
        }
        if (FDCAN1->TXBTO & pending) ++g_dm.tx_ok;
        else ++g_dm.tx_failed;
        pending = 0;
    }
    if (g_dm.attempts && now - sent_ms < 80) return;
    requested = 0;
    if (g_dm.attempts >= dm_query::kAttempts || g_dm.tx_failed >= 3 || (g_arm_view.can.psr & FDCAN_PSR_BO)) {
        g_dm.done = g_dm.attempts == dm_query::kAttempts ? 1 : 2;
        running = false;
        return;
    }
    unsigned node = 1 + g_dm.attempts % 6;
    uint8_t data[4];
    if (!dm_query::make_request(node, data)) return;
    FDCAN_TxHeaderTypeDef h{};
    h.Identifier = dm_query::kStatusId;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = FDCAN_DLC_BYTES_4;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    ++g_dm.attempts;
    sent_ms = now;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, data) != HAL_OK) {
        ++g_dm.tx_failed;
        return;
    }
    ++g_dm.queued;
    requested = node;
    pending = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
}
#endif
alignas(32) uint8_t rx[512];
volatile bool uart_error = false;
uint32_t cursor = 0;

#ifdef ARM_FOLLOW
bool recoverCan1() {
    if (HAL_FDCAN_DeInit(&hfdcan1) != HAL_OK) return false;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) return false;
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK) return false;
    return HAL_FDCAN_Start(&hfdcan1) == HAL_OK;
}

bool sendFollow(const arm_follow::Frame& f) {
    if (f.dlc != 4 && f.dlc != 8) return false;
    FDCAN_TxHeaderTypeDef h{};
    h.Identifier = f.id;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = f.dlc == 8 ? FDCAN_DLC_BYTES_8 : FDCAN_DLC_BYTES_4;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, f.data) == HAL_OK;
}
#endif

void startRx() {
    cursor = 0;
    SCB_CleanInvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(rx), sizeof(rx));
    if (HAL_UART_Receive_DMA(&huart10, rx, sizeof(rx)) != HAL_OK) { uart_error = true; }
}

void poll(uint32_t now, uint32_t elapsed) {
    auto& m = g_arm_monitor;
    if (uart_error) {
        ++m.uart_errors;
        m.link.disconnect();
        uart_error = false;
        if (HAL_UART_AbortReceive(&huart10) == HAL_OK) { startRx(); }
        else { uart_error = true; }
    } else {
        const uint32_t end = (sizeof(rx) - __HAL_DMA_GET_COUNTER(huart10.hdmarx)) % sizeof(rx);
        // 512 B at 115200 8N1 wraps in 44.4 ms. Drop ambiguous data early.
        if (elapsed >= 30) {
            ++m.poll_gaps;
            cursor = end;
            m.link.disconnect();
        }
        if (cursor != end) {
            SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(rx), sizeof(rx));
            while (cursor != end) {
                m.link.feed(rx[cursor], now);
                ++m.uart_bytes;
                cursor = (cursor + 1) % sizeof(rx);
            }
        }
    }
    m.source_fresh = m.link.fresh(now);
    if (__HAL_FDCAN_GET_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST)) {
        ++m.can_lost;
        __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST);
    }
    for (unsigned i = 0; i < 16 && HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0); ++i) {
        FDCAN_RxHeaderTypeDef header{};
        uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &header, data) != HAL_OK) { break; }
        ++m.can_frames;
        m.can_last_ms = now;
        m.can_last_id = header.Identifier;
        g_arm_view.can.record(header.Identifier, header.IdType == FDCAN_EXTENDED_ID,
                              header.DataLength, data, now);
#ifdef ARM_FOLLOW
        if (header.IdType == FDCAN_STANDARD_ID && header.RxFrameType == FDCAN_DATA_FRAME &&
            header.FDFormat == FDCAN_CLASSIC_CAN) {
            follow_ctl.rx(now, header.Identifier, header.DataLength, data);
        }
#endif
#ifdef ARM_TRACE
        recorder.reply(g_trace, now, header.IdType==FDCAN_STANDARD_ID &&
                       header.RxFrameType==FDCAN_DATA_FRAME && header.FDFormat==FDCAN_CLASSIC_CAN,
                       header.Identifier, header.DataLength, data);
#endif
#ifdef ARM_DM_QUERY
        if (running && header.IdType == FDCAN_STANDARD_ID)
            g_dm.record(requested, header.Identifier, data, header.DataLength, now - sent_ms);
#endif
    }
    auto& v = g_arm_view;
    v.now_ms = now;
    ++v.polls;
    v.uart_bytes = m.uart_bytes;
    v.uart_errors = m.uart_errors;
    v.poll_gaps = m.poll_gaps;
    v.frames_0302 = m.link.frames_0302;
    v.frames_0311 = m.link.frames_0311;
    v.rejected = m.link.rejected;
    v.stale = m.link.stale;
    v.invalid = m.link.invalid;
    v.transport_fresh = m.link.transport_fresh(now);
    v.source_fresh = m.source_fresh;
    v.source_ms = m.link.sample.source_ms;
    v.online = m.link.sample.online;
    v.flags = m.link.sample.flags;
    for (unsigned ch = 0; ch < 6; ++ch)
        v.q_by_id[arm::node_by_channel[ch] - 1] = m.link.sample.q[ch];
    v.can.lost = m.can_lost;
    v.can.psr = FDCAN1->PSR;
    v.can.ecr = FDCAN1->ECR;
    v.can.cccr = FDCAN1->CCCR;
#ifdef ARM_FOLLOW
    {
        arm_follow::Source src{};
        for (unsigned ch = 0; ch < 6; ++ch) src.q[ch] = m.link.sample.q[ch];
        src.serial = v.frames_0302 + v.frames_0311;
        src.source_ms = m.link.sample.source_ms;
        src.online = m.link.sample.online;
        src.flags = m.link.sample.flags;
        src.keys = m.link.sample.keys;
        src.fresh = v.transport_fresh;
        if ((follow_ctl.report().phase == arm_follow::Observe ||
             follow_ctl.report().phase == arm_follow::Home) &&
            (FDCAN1->PSR & FDCAN_PSR_BO) && now - last_can_recover >= 500u) {
            if (recoverCan1()) last_can_recover = now;
        }
        const uint32_t ecr = FDCAN1->ECR;
        const bool lost = m.can_lost != follow_lost;
        follow_lost = m.can_lost;
        const bool bus_ok = !(FDCAN1->PSR & (FDCAN_PSR_BO | FDCAN_PSR_EP))
                           && (ecr & 0xffu) < 96u && ((ecr >> 8) & 0x7fu) < 96u && !lost;
        const bool tx_ready = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0;
        const uint32_t request = g_follow_request;
        if (request) g_follow_request = 0;
        arm_follow::Tuning tuning;
        std::memcpy(&tuning, const_cast<const arm_follow::Tuning*>(&g_follow_tuning),
                    sizeof(tuning));
        const auto action = follow_ctl.step(now, src, bus_ok, tx_ready, request, tuning);
        if (action.type != arm_follow::NoAction && !sendFollow(action.frame)) {
            follow_ctl.txFailed(now);
        }
        const auto& link_diag = follow_ctl.linkDiagnostics();
        std::memcpy(const_cast<arm_follow::LinkDiagnostics*>(&g_follow_link), &link_diag, sizeof(link_diag));
        const auto& view = follow_ctl.report();
        std::memcpy(const_cast<arm_follow::Report*>(&g_follow), &view, sizeof(view));
    }
#endif
#ifdef ARM_TRACE
    trace_poll(now);
#endif
#ifdef ARM_DM_QUERY
#ifdef ARM_CALIBRATION
    if (capture.step(g_cal, v, g_dm, m.link.sample.version==0x26)) {
        g_dm.attempts=g_dm.queued=g_dm.tx_ok=g_dm.tx_failed=0;
        g_dm.done=g_dm.mask=g_dm.unmatched=0;
        for (auto& r:g_dm.axis) {
            r.feedback_id=r.count=r.status=r.pos_raw=r.vel_raw=r.torque_raw=r.t_mos=r.t_rotor=0;
        }
        g_dm.trigger=dm_query::kStart;
    }
    if (g_cal.phase!=cal::Collecting) {
        if (pending && HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1,pending))
            HAL_FDCAN_AbortTxRequest(&hfdcan1,pending);
        pending=requested=0;
        running=false;
    } else survey(now);
    arm_status::update(now,v.transport_fresh,v.online,
                       g_cal.phase==cal::Invalid ? 4u : v.flags);
#else
    survey(now);
#endif
#else
#ifdef ARM_FOLLOW
    uint32_t status_mask = v.online;
    uint32_t status_flags = v.flags;
    const uint32_t phase = follow_ctl.report().phase;
    bool status_transport = v.transport_fresh;
    if (phase == arm_follow::Hold || phase == arm_follow::Follow) {
        status_mask = 0x3f;
        status_flags = 1;
        status_transport = true;
    } else if (phase == arm_follow::Fault) {
        status_flags = 4;
    }
    arm_status::update(now, status_transport, status_mask, status_flags);
#else
    arm_status::update(now, v.transport_fresh, v.online, v.flags);
#endif
#endif
}
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* uart) {
    if (uart == &huart10) { uart_error = true; }
}
extern "C" void Arm_Init(void) {
    __HAL_RCC_DMA2_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);
    MX_USART10_UART_Init();
    if (huart10.Init.BaudRate != 115200) { Error_Handler(); }
    // CubeMX leaves CAN in configuration mode until HAL_FDCAN_Start.
    MX_FDCAN1_Init();
#if defined(ARM_DM_QUERY) || defined(ARM_TRACE) || defined(ARM_FOLLOW)
    hfdcan1.Init.AutoRetransmission = DISABLE;
    hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
#else
    hfdcan1.Init.Mode = FDCAN_MODE_BUS_MONITORING;
#endif
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan1) != HAL_OK) { Error_Handler(); }
}
extern "C" void ArmMonitor_Task(void const*) {
#if !defined(ARM_DM_QUERY) || defined(ARM_CALIBRATION)
    arm_status::init();
#endif
#ifdef ARM_FOLLOW
    follow_ctl.reset(HAL_GetTick());
#endif
    TickType_t wake = xTaskGetTickCount();
    uint32_t last = HAL_GetTick();
    startRx();
    for (;;) {
        const uint32_t now = HAL_GetTick();
        poll(now, now - last);
        last = now;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    }
}
