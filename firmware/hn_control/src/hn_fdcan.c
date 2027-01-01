// SPDX-License-Identifier: Apache-2.0
#include "hn_fdcan.h"
#include "hn_receiver.h"

#include <string.h>

enum { STOP_ID = 0x080, HEARTBEAT_ID = 0x100 };
_Static_assert(HN_FDCAN_DEPTH >= (unsigned)HN_LEGS, "FIFO must hold one IF-12 group");
_Static_assert(HN_LEN == 64, "expected CAN FD DLC 15");

void hn_fdcan_purge(hn_fdcan *f)
{
    if (!f) return;
    f->head = f->count = 0;
    f->stop_pending = f->tx_pending = false;
    memset(f->rx, 0, sizeof f->rx);
    memset(f->tx, 0, sizeof f->tx);
    f->stop = (hn_frame){0};
    // Events captured before a local purge cannot repopulate the receiver.
    f->captured_us = f->now_us;
}

void hn_fdcan_fail(hn_fdcan *f, hn_fdcan_fault reason)
{
    if (!f || f->fault != HN_FDCAN_OK) return;
    f->fault = reason == HN_FDCAN_OK ? HN_FDCAN_FORMAT : reason;
    hn_fdcan_purge(f);
}

static bool advance(hn_fdcan *f, uint64_t now)
{
    if (!f || f->fault != HN_FDCAN_OK) return false;
    if (now < f->now_us) {
        hn_fdcan_fail(f, HN_FDCAN_CLOCK);
        return false;
    }
    f->now_us = now;
    return true;
}

hn_fdcan_result hn_fdcan_push(hn_fdcan *f, const hn_fdcan_packet *p,
                              uint64_t captured, uint64_t now)
{
    if (!advance(f, now)) return HN_FDCAN_FAULT;
    if (captured < f->captured_us || captured > now) {
        hn_fdcan_fail(f, HN_FDCAN_CLOCK);
        return HN_FDCAN_FAULT;
    }
    f->captured_us = captured;
    if (!p || !p->fd || p->extended || p->remote || p->dlc != HN_FDCAN_DLC ||
        p->frame.len != HN_LEN || p->frame.id > 0x7ff) {
        hn_fdcan_fail(f, HN_FDCAN_FORMAT);
        return HN_FDCAN_FAULT;
    }
    const uint16_t id = p->frame.id;
    if (id == STOP_ID) {
        if (!f->stop_pending) {
            hn_fdcan_purge(f);
            f->stop = p->frame;
            f->stop_pending = true;
        }
        return HN_FDCAN_STOP;
    }
    if (f->stop_pending) return HN_FDCAN_FILTERED;
    if (id == HN_HANDOVER_ID) return HN_FDCAN_HANDOVER;
    if (id != HEARTBEAT_ID && (id < HN_FDCAN_COMMAND || id >= HN_FDCAN_COMMAND + HN_LEGS))
        return HN_FDCAN_FILTERED;
    if (f->count == HN_FDCAN_DEPTH) {
        hn_fdcan_fail(f, HN_FDCAN_OVERFLOW);
        return HN_FDCAN_FAULT;
    }
    f->rx[(f->head + f->count) % HN_FDCAN_DEPTH] = p->frame;
    ++f->count;
    return HN_FDCAN_QUEUED;
}

hn_fdcan_result hn_fdcan_pop(hn_fdcan *f, hn_frame *out, uint64_t now)
{
    if (!out) {
        hn_fdcan_fail(f, HN_FDCAN_FORMAT);
        return HN_FDCAN_FAULT;
    }
    *out = (hn_frame){0};
    if (!advance(f, now)) return HN_FDCAN_FAULT;
    if (f->stop_pending) {
        *out = f->stop;
        f->stop = (hn_frame){0};
        f->stop_pending = false;
        return HN_FDCAN_STOP;
    }
    if (!f->count) return HN_FDCAN_EMPTY;
    *out = f->rx[f->head];
    f->head = (f->head + 1) % HN_FDCAN_DEPTH;
    --f->count;
    return HN_FDCAN_QUEUED;
}

// Only whole report snapshots can cross this boundary. The host still decides
// whether this sequence and the original measurement time are fresh enough.
static bool snapshot(const hn_frame *frames, uint64_t now)
{
    hn_message status;
    if (!frames || !hn_decode(frames, &status) || status.kind != HN_STATUS ||
        status.body.status.mcu_ms > now / 1000) return false;
    uint32_t sample_ms = 0;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        hn_message fb;
        if (!hn_decode(frames + leg + 1, &fb) || fb.kind != HN_FB || fb.part != leg ||
            fb.seq != status.seq || !hn_same_identity(fb.identity, status.identity) ||
            fb.body.fb.mcu_ms > status.body.status.mcu_ms ||
            (leg && fb.body.fb.mcu_ms != sample_ms)) return false;
        sample_ms = fb.body.fb.mcu_ms;
    }
    return true;
}

bool hn_fdcan_stage(hn_fdcan *f, const hn_frame frames[1 + HN_LEGS], uint64_t now)
{
    if (!advance(f, now) || f->stop_pending) return false;
    if (!snapshot(frames, now)) {
        hn_fdcan_fail(f, HN_FDCAN_FORMAT);
        return false;
    }
    memcpy(f->tx, frames, sizeof f->tx);
    f->tx_pending = true;
    return true;
}

bool hn_fdcan_deliver(hn_fdcan *f, hn_frame out[1 + HN_LEGS], uint64_t now)
{
    if (!out) {
        hn_fdcan_fail(f, HN_FDCAN_FORMAT);
        return false;
    }
    memset(out, 0, sizeof f->tx);
    if (!advance(f, now) || f->stop_pending || !f->tx_pending) return false;
    if (!snapshot(f->tx, now)) {
        hn_fdcan_fail(f, HN_FDCAN_FORMAT);
        return false;
    }
    memcpy(out, f->tx, sizeof f->tx);
    memset(f->tx, 0, sizeof f->tx);
    f->tx_pending = false;
    return true;
}
