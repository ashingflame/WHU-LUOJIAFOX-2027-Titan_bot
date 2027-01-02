#pragma once
#include "dm_query.hpp"
#include <cstdint>

// One explicit SWD request records up to one minute of disabled drive feedback.
// Each accepted reply belongs to the single outstanding status request.
namespace arm_trace {
constexpr uint32_t startKey=0x54524331u;
constexpr uint32_t duration=60000, interval=10, capacity=duration/interval;
enum State : uint32_t { Idle, Recording, Complete, Failed };
enum Reason : uint32_t { Ok, Bus, Tx, Timeout, Frame, Drive, Lost };
struct Sample { uint32_t ms, node_pos; };
struct Log {
    uint32_t request, state, reason, epoch, start, count, sent, detail;
    Sample sample[capacity];
};
static_assert(sizeof(Log)==32+8*capacity, "SWD trace layout");
struct Capture {
    uint32_t sent_at=0, waiting=0, lost=0;
    void fail(volatile Log& log, Reason why, uint32_t detail=0) {
        log.reason=why; log.detail=detail;
        log.state=Failed;
        waiting=0;
    }
    void reply(volatile Log& log, uint32_t now, bool standard_data,
               uint32_t id, uint32_t len, const uint8_t* data) {
        if (log.state!=Recording) return;
        if (!waiting || !standard_data || len!=8 || id!=(waiting==4?18u:0u) ||
            (data[0]&15u)!=waiting || log.count>=capacity) {
            fail(log, Frame, id); return;
        }
        if (now-sent_at>=interval || now-log.start>=duration) {
            fail(log,Timeout,waiting); return;
        }
        if ((data[0]>>4)!=0) { fail(log,Drive,data[0]); return; }
        auto& s=log.sample[log.count];
        s.ms=now-log.start;
        s.node_pos=(waiting<<16)|(uint32_t(data[1])<<8)|data[2];
        ++log.count;
        waiting=0;
    }
    unsigned step(volatile Log& log, uint32_t now, bool bus_error,
                  uint32_t missed, bool tx_busy) {
        const uint32_t cmd=log.request;
        if (cmd) log.request=0;
        if (log.state!=Recording) {
            if (cmd!=startKey || tx_busy) return 0;
            ++log.epoch;
            log.reason=Ok; log.detail=0; log.start=now;
            log.sent=0; log.count=0;
            waiting=0; lost=missed;
            log.state=Recording;
        }
        if (bus_error) { fail(log,Bus); return 0; }
        if (missed!=lost) { fail(log,Lost); return 0; }
        if (now-log.start>=duration) {
            if (waiting || tx_busy) fail(log,Timeout,waiting);
            else log.state=Complete;
            return 0;
        }
        if (log.sent && now-sent_at<interval) return 0;
        if (waiting || tx_busy) { fail(log,Timeout,waiting); return 0; }
        if (log.sent>=capacity || duration-(now-log.start)<interval) return 0;
        waiting=log.sent%6+1;
        ++log.sent;
        sent_at=now;
        return waiting;
    }
};
}
