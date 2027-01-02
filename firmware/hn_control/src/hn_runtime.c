// SPDX-License-Identifier: Apache-2.0
// Memory-only MCU event dispatcher. A hardware binding would additionally need
// measured worst-case timing, true peripheral cancellation and a separate IWDG.
#include "hn_runtime.h"

#include <string.h>

_Static_assert((unsigned)HN_GROUP_US <= HN_SERVICE_US, "unexpected motion period");

static void drain(hn_runtime *r)
{
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
        hn_serial_drain(&r->bus[leg], r->now_us);
}

static void sync_stop(hn_runtime *r)
{
    if (r->control.stop != HN_RUN && !r->halted) {
        r->halted = true;
        r->armed = false;
        drain(r);  // Retire all pending motion descriptors before any brake sweep.
    }
}

// Check before every effect, including a late foreground wake-up. A missed
// deadline inhibits even braking. It cannot imply that an old motor target
// ceased to produce torque or that a contactor physically opened.
static bool clock_event(hn_runtime *r, uint64_t us)
{
    if (!r || !r->control.rx.identity.generation) return false;
    const bool invalid = us < r->now_us || us / 1000 > UINT32_MAX;
    if (!invalid) r->now_us = us;
    if (invalid || (!r->watchdog && r->now_us - r->serviced_us >= HN_WATCHDOG_US)) {
        if (invalid) r->clock_fault = true;
        else {
            r->watchdog = true;
            r->tripped_us = r->serviced_us + HN_WATCHDOG_US;
        }
        r->inhibited = true;
        hn_control_set_interlock(&r->control, true, r->now_us);
        sync_stop(r);
        drain(r);
    }
    return !invalid;
}

static bool advance(hn_runtime *r, uint64_t us)
{
    if (!clock_event(r, us)) return false;
    hn_control *c = &r->control;
    const bool partial_expired = c->rx.next_part && us / 1000 >= c->rx.pending_until;
    hn_control_tick(c, us);
    if (partial_expired) hn_control_io_fault(c, HN_NO_AXIS, us);
    sync_stop(r);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        hn_serial *s = &r->bus[leg];
        // A missing brake reply retires this axis, not the remainder of
        // the leg. Reuse still requires an explicit purge and quiet time.
        if (hn_serial_tick(s, us) == HN_SERIAL_TIMEOUT) hn_serial_drain(s, us);
    }
    return true;
}

bool hn_runtime_boot(hn_runtime *r, hn_identity id, uint64_t us)
{
    if (!r || r->inhibited || !hn_control_bind(&r->control, id, us)) return false;
    r->now_us = r->serviced_us = us;
    drain(r);
    return true;
}

bool hn_runtime_flushed(hn_runtime *r, unsigned leg, uint64_t us)
{
    return advance(r, us) && !r->inhibited && leg < HN_LEGS &&
           hn_serial_flushed(&r->bus[leg], us);
}

bool hn_runtime_arm(hn_runtime *r, bool local_clear, uint64_t us)
{
    if (!advance(r, us) || !local_clear || r->armed || r->halted || r->inhibited) return false;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
        if (!hn_serial_ready(&r->bus[leg], us)) return false;
    r->armed = true;
    return true;
}

void hn_runtime_watch(hn_runtime *r, uint64_t us)
{
    advance(r, us);
}

bool hn_runtime_service(hn_runtime *r, uint64_t us)
{
    if (!advance(r, us) || r->watchdog || r->clock_fault || us == r->serviced_us) return false;
    r->serviced_us = us;
    return true;
}

void hn_runtime_interlock(hn_runtime *r, bool asserted, uint64_t us)
{
    if (!r) return;
    if (asserted) r->inhibited = true;
    if (!r->control.rx.identity.generation) {
        hn_control_set_interlock(&r->control, asserted, us);
        return;
    }
    if (!advance(r, us) || r->watchdog || r->clock_fault) return;
    hn_control_set_interlock(&r->control, asserted, us);
    sync_stop(r);
    if (asserted) drain(r);
}

// A duplicate can be rejected by the port or the serial parser. In both
// cases the completed brake ticket remains evidence until the next transfer.
static unsigned response_slot(const hn_serial *s)
{
    if (!s) return HN_NO_AXIS;
    const bool completed_brake = s->used == HN_MOTOR_RX_LEN && s->ticket.mode == HN_MOTOR_BRAKE;
    return s->active || completed_brake ? s->ticket.slot : HN_NO_AXIS;
}

void hn_runtime_io_fault(hn_runtime *r, unsigned leg, uint64_t us)
{
    if (!advance(r, us) || r->inhibited) return;
    hn_serial *s = leg < HN_LEGS ? &r->bus[leg] : NULL;
    const unsigned slot = response_slot(s);
    if (r->halted && s) {
        if (slot < HN_AXES) r->control.brake_failed |= (uint16_t)(1u << slot);
        hn_serial_drain(s, us);
    }
    hn_control_io_fault(&r->control, slot, us);
    sync_stop(r);
}

hn_result hn_runtime_receive(hn_runtime *r, const hn_frame *frame, uint64_t us)
{
    if (!advance(r, us) || r->halted || r->inhibited) return HN_BLOCKED;
    hn_control *c = &r->control;
    hn_message msg;
    if (frame && hn_decode(frame, &msg) && msg.kind == HN_CMD) {
        // No mailboxes for future motion. A new part 0 must not displace an
        // incomplete group or a target that has not finished on all 12 axes.
        if (!r->armed) {
            // A command observed before the local grant must never be
            // reconstructible after it, even if we saw only a trailing part.
            if (hn_same_identity(c->rx.identity, msg.identity) && msg.seq > c->rx.highest_seq)
                c->rx.highest_seq = msg.seq;
            return HN_BLOCKED;
        }
        if (c->busy || c->rx.ready || (!msg.part && c->rx.next_part)) {
            hn_control_io_fault(c, HN_NO_AXIS, us);
            sync_stop(r);
            return HN_ORDER;
        }
    }
    const hn_result result = frame ? hn_control_receive(c, frame, us) : HN_BAD_FRAME;
    // Transport-only rejection can leave an older queued group usable. The
    // integrated runtime revokes it instead of trying a different command.
    if (result != HN_OK) hn_control_io_fault(c, HN_NO_AXIS, us);
    sync_stop(r);
    return result;
}

bool hn_runtime_begin(hn_runtime *r, uint64_t us)
{
    if (!advance(r, us) || !r->armed || r->halted || r->inhibited) return false;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
        if (!hn_serial_ready(&r->bus[leg], us)) return false;
    const bool ok = hn_control_begin(&r->control, us);
    sync_stop(r);
    return ok;
}

bool hn_runtime_take(hn_runtime *r, unsigned leg, bool brake, uint64_t us, hn_transmission *out)
{
    if (out) *out = (hn_transmission){0};
    if (!advance(r, us) || !out || leg >= HN_LEGS || r->inhibited ||
        (brake ? !r->halted : !r->armed) || !hn_serial_ready(&r->bus[leg], us)) return false;
    hn_control *c = &r->control;
    hn_transmission tx;
    if (!(brake ? hn_control_brake : hn_control_take)(c, leg, us, &tx)) {
        sync_stop(r);
        return false;
    }
    if (!hn_serial_start(&r->bus[leg], tx.ticket, us)) {
        // No dispatch on descriptor rejection. Retire only the unsent slot.
        hn_round *round = brake ? &c->brake : &c->motion;
        round->sent &= (uint16_t)~(1u << tx.ticket.slot);
        round->sent_us[tx.ticket.slot] = 0;
        hn_control_io_fault(c, tx.ticket.slot, us);
        sync_stop(r);
        return false;
    }
    *out = tx;
    return true;
}

hn_serial_result hn_runtime_rx(hn_runtime *r, unsigned leg, hn_ticket captured, uint64_t received,
                               const uint8_t *data, size_t len, bool last, bool error, uint64_t us)
{
    if (!clock_event(r, us) || r->inhibited) return HN_SERIAL_FAULT;
    hn_control *c = &r->control;
    if (leg >= HN_LEGS) {
        hn_control_io_fault(c, HN_NO_AXIS, us);
        sync_stop(r);
        return HN_SERIAL_FAULT;
    }
    hn_serial *s = &r->bus[leg];
    const unsigned slot = response_slot(s);
    hn_serial_result result = hn_serial_rx(s, captured, received, data, len, last, error, us);
    if (result == HN_SERIAL_COMPLETE) {
        if (!hn_control_reply(c, leg, s->ticket, s->bytes, sizeof s->bytes, us))
            result = HN_SERIAL_FAULT;
    } else if (result == HN_SERIAL_FAULT || result == HN_SERIAL_TIMEOUT) {
        // Let control account for an expired window before marking a failed
        // reply. An RX callback can be the very first poll at the deadline.
        hn_control_io_fault(c, slot, us);
        if (r->halted && slot < HN_AXES) c->brake_failed |= (uint16_t)(1u << slot);
    }
    sync_stop(r);
    if (r->halted && (result == HN_SERIAL_FAULT || result == HN_SERIAL_TIMEOUT))
        hn_serial_drain(s, us);
    advance(r, us);  // A discarded callback cannot defer another leg's timeout.
    return result;
}

bool hn_runtime_report(hn_runtime *r, uint32_t seq, uint64_t us, hn_frame out[1 + HN_LEGS])
{
    if (!out) return false;
    memset(out, 0, (1 + HN_LEGS) * sizeof(*out));
    if (!advance(r, us) || !hn_control_report(&r->control, seq, us, out)) return false;
    // A later independent inhibit must remain visible even if CUT was first
    // and the external button has since been released.
    if (r->inhibited && r->control.stop == HN_CUT) {
        hn_message status;
        if (!hn_decode(out, &status)) return false;
        status.body.status.fault_bits |= 1u;
        return hn_encode(&status, out);
    }
    return true;
}
