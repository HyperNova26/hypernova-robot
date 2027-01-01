// SPDX-License-Identifier: Apache-2.0
#ifndef HN_FDCAN_H
#define HN_FDCAN_H

#include "hn_link.h"

#ifdef __cplusplus
extern "C" {
#endif

// SIM only. One zero-initialized peripheral, serialized events, no registers or
// transport. Times are local capture/queue times, not a measurement of bus delay.
enum { HN_FDCAN_DEPTH = 4, HN_FDCAN_DLC = 15, HN_FDCAN_COMMAND = 0x120 };

typedef struct {
    hn_frame frame;
    uint8_t dlc;
    bool fd, extended, remote;
} hn_fdcan_packet;

typedef enum {
    HN_FDCAN_EMPTY, HN_FDCAN_QUEUED, HN_FDCAN_STOP, HN_FDCAN_FILTERED, HN_FDCAN_FAULT,
    HN_FDCAN_HANDOVER
} hn_fdcan_result;

typedef enum {
    HN_FDCAN_OK, HN_FDCAN_BUS_OFF, HN_FDCAN_LOSS, HN_FDCAN_OVERFLOW,
    HN_FDCAN_FORMAT, HN_FDCAN_CLOCK
} hn_fdcan_fault;

typedef struct {
    hn_frame rx[HN_FDCAN_DEPTH], stop, tx[1 + HN_LEGS];
    uint64_t captured_us, now_us;
    hn_fdcan_fault fault;
    uint8_t head, count;
    bool stop_pending, tx_pending;
} hn_fdcan;

// A STOP uses a dedicated slot and purges even a full FIFO. Pop it immediately
// into hn_runtime_receive. The runtime validates payload, CRC and authority.
// HANDOVER is a synchronous indication to check the received frame in-place.
// It cannot discard a pending STOP or hide queued traffic from the board.
hn_fdcan_result hn_fdcan_push(hn_fdcan *f, const hn_fdcan_packet *packet,
                              uint64_t captured_us, uint64_t now_us);
hn_fdcan_result hn_fdcan_pop(hn_fdcan *f, hn_frame *out, uint64_t now_us);
// Preserve the first fault and clock across queue resets. A fault is terminal
// for this instance. Transport recovery cannot grant a new boot or authority.
void hn_fdcan_fail(hn_fdcan *f, hn_fdcan_fault reason);
void hn_fdcan_purge(hn_fdcan *f);

// Replace the entire pending STATUS + four FB set. One successful delivery at
// most, with the original sample timestamps. No CAN arbitration time is modeled.
bool hn_fdcan_stage(hn_fdcan *f, const hn_frame frames[1 + HN_LEGS], uint64_t now_us);
bool hn_fdcan_deliver(hn_fdcan *f, hn_frame out[1 + HN_LEGS], uint64_t now_us);

#ifdef __cplusplus
}
#endif
#endif
