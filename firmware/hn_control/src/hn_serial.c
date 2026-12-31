// SPDX-License-Identifier: Apache-2.0
#include "hn_serial.h"

#include <string.h>

// 4 Mbps, 8N1. At this resolution one byte takes 2.5 microseconds.
_Static_assert((5 * (HN_MOTOR_TX_LEN + HN_MOTOR_RX_LEN) + 1) / 2 == HN_WIRE_US,
               "unexpected serial frame duration");

static bool valid(hn_ticket t)
{
    return t.identity.host_boot && t.identity.mcu_boot && t.identity.generation &&
           hn_lookup_axis(t.identity.board, t.identity.config, t.slot) &&
           ((t.mode == HN_MOTOR_FOC && t.seq) || (t.mode == HN_MOTOR_BRAKE && !t.seq));
}

static bool same(hn_ticket a, hn_ticket b)
{
    return hn_same_identity(a.identity, b.identity) &&
           a.seq == b.seq && a.slot == b.slot && a.mode == b.mode;
}

static hn_serial_result invalidate(hn_serial *s, hn_serial_result reason)
{
    s->active = s->draining = s->flushed = false;
    s->used = 0;
    memset(s->bytes, 0, sizeof(s->bytes));
    return reason;
}

static bool advance(hn_serial *s, uint64_t now)
{
    if (!s) return false;
    if (now < s->now_us) {
        invalidate(s, HN_SERIAL_FAULT);
        return false;
    }
    s->now_us = now;
    return true;
}

bool hn_serial_drain(hn_serial *s, uint64_t now)
{
    if (!advance(s, now)) return false;
    invalidate(s, HN_SERIAL_IDLE);
    s->draining = true;
    return true;
}

bool hn_serial_flushed(hn_serial *s, uint64_t now)
{
    if (!advance(s, now) || !s->draining) return false;
    s->flushed = true;
    s->quiet_us = now;
    return true;
}

bool hn_serial_ready(const hn_serial *s, uint64_t now)
{
    return s && !s->active && s->flushed && now >= s->now_us &&
           now - s->quiet_us >= (s->draining ? HN_REPLY_US : HN_TURN_US);
}

bool hn_serial_start(hn_serial *s, hn_ticket ticket, uint64_t now)
{
    if (!advance(s, now) || !hn_serial_ready(s, now) || !valid(ticket) ||
        now > UINT64_MAX - HN_REPLY_US) return false;
    s->active = true;
    s->draining = false;
    s->ticket = ticket;
    s->sent_us = now;
    s->received_us = 0;
    s->used = 0;
    memset(s->bytes, 0, sizeof(s->bytes));
    return true;
}

hn_serial_result hn_serial_tick(hn_serial *s, uint64_t now)
{
    if (!advance(s, now)) return HN_SERIAL_FAULT;
    if (s->active && now - s->sent_us >= HN_REPLY_US)
        return invalidate(s, HN_SERIAL_TIMEOUT);
    return HN_SERIAL_IDLE;
}

hn_serial_result hn_serial_rx(hn_serial *s, hn_ticket captured, uint64_t received,
                              const uint8_t *data, size_t length, bool last, bool error,
                              uint64_t now)
{
    // Processing time controls the deadline even for an earlier DMA capture.
    const hn_serial_result timer = hn_serial_tick(s, now);
    if (timer != HN_SERIAL_IDLE) return timer;
    if (s->draining) {
        s->quiet_us = now;
        return HN_SERIAL_STALE;
    }
    if (!same(captured, s->ticket)) {
        // A prior boot may use a different clock epoch. With the same boots,
        // only discard a queued event known to predate the active transfer.
        if (valid(captured) && (captured.identity.host_boot != s->ticket.identity.host_boot ||
            captured.identity.mcu_boot != s->ticket.identity.mcu_boot || received < s->sent_us))
            return HN_SERIAL_STALE;
        return invalidate(s, HN_SERIAL_FAULT);
    }
    if (!s->active || error || !data || !length || s->used >= HN_MOTOR_RX_LEN ||
        length > HN_MOTOR_RX_LEN - (size_t)s->used || received < s->sent_us || received > now)
        return invalidate(s, HN_SERIAL_FAULT);

    const size_t total = s->used + length;
    if (last != (total == HN_MOTOR_RX_LEN) ||
        received - s->sent_us < (5 * (HN_MOTOR_TX_LEN + total) + 1) / 2 ||
        (s->used && (received <= s->received_us || received - s->received_us < 5 * length / 2)))
        return invalidate(s, HN_SERIAL_FAULT);
    memcpy(s->bytes + s->used, data, length);
    s->used = (uint8_t)total;
    s->received_us = received;
    if (!last) return HN_SERIAL_PARTIAL;
    s->active = false;
    s->quiet_us = now;
    return HN_SERIAL_COMPLETE;
}
