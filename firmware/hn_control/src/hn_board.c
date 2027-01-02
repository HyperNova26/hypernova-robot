// SPDX-License-Identifier: Apache-2.0
// Serialized virtual ISR and foreground boundary. No hardware access.
#include "hn_board.h"

#include <string.h>

static hn_identity identity(const hn_board *b)
{
    return b->runtime.control.rx.identity;
}

static void request_catch(hn_board *b)
{
    if (b->catch_requested) return;
    b->catch_requested = true;
    b->requested_us = b->now_us;
}

static void abort_support(hn_board *b)
{
    hn_support *s = &b->support;
    if (!s->active) return;
    request_catch(b);
    s->active = false;
    s->phase = b->runtime.inhibited ? HN_SUPPORT_INHIBITED : HN_SUPPORT_ABORTED;
    const hn_round *r = &s->round;
    for (unsigned i = 0; i < HN_AXES; ++i)
        if ((r->sent & ~r->answered & (1u << i)) && b->now_us - r->sent_us[i] >= HN_REPLY_US)
            s->timeout_mask |= (uint16_t)(1u << i);
    memset(s->commands, 0, sizeof s->commands);
    for (unsigned i = 0; i < HN_LEGS; ++i) {
        hn_serial_drain(&b->runtime.bus[i], b->now_us);
        hn_uart_cancel(&b->uart[i]);
    }
}

static bool fresh(const hn_board *b, uint64_t sample_us, uint64_t now_us)
{
    return sample_us <= b->now_us && now_us >= b->now_us &&
           now_us - sample_us < HN_POWER_FRESH_US;
}

bool hn_board_inputs_valid(const hn_board *b, uint64_t now_us)
{
    return b && !b->runtime.inhibited && b->power_monitored && b->power_good &&
           b->safety == HN_SAFETY_ALL &&
           fresh(b, b->power_us, now_us) && fresh(b, b->safety_us, now_us);
}

static bool supplied(const hn_board *b)
{
    return hn_board_inputs_valid(b, b->now_us);
}

// Cancel all retired transfers, including any that were waiting for UART TC.
// No local restart or FIFO reset can manufacture a fresh motor acknowledgment.
static void sync_ports(hn_board *b)
{
    const hn_runtime *r = &b->runtime;
    if (b->support.active) {
        if (r->inhibited || !hn_support_current(&b->support, b->now_us)) abort_support(b);
    }
    // A request for independent mechanical support is not an acknowledgement
    // of its presence or engagement. Never wait for the brake sweep to finish.
    const hn_control *c = &r->control;
    const bool unsupported = !b->support.active && (c->motion.sent || c->confirmed);
    if ((b->armed_us && r->inhibited) ||
        (r->halted && (unsupported || c->failed_slot < HN_AXES || c->brake_failed)))
        request_catch(b);
    if ((r->halted && !b->halt_seen) || (r->inhibited && !b->inhibit_seen)) {
        hn_fdcan_purge(&b->can);
        b->halt_seen = r->halted;
        b->inhibit_seen = r->inhibited;
    }
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
        if (!r->bus[leg].active && b->uart[leg].phase != HN_UART_IDLE)
            hn_uart_cancel(&b->uart[leg]);
}

// At least one observation per half range is required. A wrap of the 32-bit
// microsecond counter is distinct from the IF-12 millisecond epoch limit.
static bool stamp(hn_board *b, uint32_t now)
{
    if (!b || !identity(b).generation || b->timer_fault) return false;
    const uint32_t elapsed = now - (uint32_t)b->now_us;
    if (elapsed > INT32_MAX || (b->now_us + elapsed) / 1000 > UINT32_MAX) {
        b->timer_fault = true;
        hn_runtime_interlock(&b->runtime, true, b->now_us);
        sync_ports(b);
        return false;
    }
    b->now_us += elapsed;
    // Check the previous sample before any effect, including an RX completion
    // (which bypasses poll) or a new sample arriving exactly at expiry.
    if (!b->runtime.inhibited &&
        ((b->power_monitored && !fresh(b, b->power_us, b->now_us)) ||
         (b->safety && !fresh(b, b->safety_us, b->now_us)))) {
        hn_runtime_interlock(&b->runtime, true, b->now_us);
        sync_ports(b);
    }
    return true;
}

static bool timestamp(const hn_board *b, uint32_t captured, uint64_t *us)
{
    const uint32_t age = (uint32_t)b->now_us - captured;
    if (age > INT32_MAX || age > b->now_us) return false;
    *us = b->now_us - age;
    return true;
}

static bool poll(hn_board *b, uint32_t now)
{
    if (!stamp(b, now)) return false;
    const uint16_t before = b->runtime.control.brake_failed;
    hn_runtime_watch(&b->runtime, b->now_us);
    if (b->runtime.control.brake_failed != before) b->can.tx_pending = false;
    sync_ports(b);
    return true;
}

static void retire_io(hn_board *b, unsigned leg)
{
    b->can.tx_pending = false;
    // Never account a failed local FOC descriptor as a failed brake.
    if (b->support.active && leg < HN_LEGS && b->runtime.bus[leg].active) {
        b->support.failed_slot = b->runtime.bus[leg].ticket.slot;
        b->support.detail = HN_MOTOR_INVALID;
    }
    abort_support(b);
    hn_runtime_io_fault(&b->runtime, leg, b->now_us);
}

static void fault(hn_board *b, unsigned leg)
{
    retire_io(b, leg);
    sync_ports(b);
}

bool hn_board_boot(hn_board *b, hn_identity id, uint32_t now)
{
    if (!b || b->timer_fault || b->can.fault != HN_FDCAN_OK) return false;
    for (unsigned i = 0; i < HN_LEGS; ++i) {
        const hn_uart_id port = hn_uart_route(id, i);
        if (port == HN_UART_NONE || hn_uart_leg(id, port) != i) return false;
    }
    if (!hn_runtime_boot(&b->runtime, id, now)) return false;
    b->now_us = b->can.now_us = now;
    hn_fdcan_purge(&b->can);
    return true;
}

bool hn_board_flushed(hn_board *b, hn_uart_id port, uint32_t now)
{
    if (!poll(b, now)) return false;
    const unsigned leg = hn_uart_leg(identity(b), port);
    return leg < HN_LEGS && b->uart[leg].phase == HN_UART_IDLE &&
           hn_runtime_flushed(&b->runtime, leg, b->now_us);
}

bool hn_board_arm(hn_board *b, bool local_clear, uint32_t now)
{
    if (!poll(b, now) || !supplied(b) || b->can.count || b->can.fault != HN_FDCAN_OK ||
        !hn_runtime_arm(&b->runtime, local_clear, b->now_us)) return false;
    b->armed_us = b->now_us;
    return true;
}

void hn_board_watch(hn_board *b, uint32_t now)
{
    poll(b, now);
}

void hn_board_power(hn_board *b, bool good, uint32_t now)
{
    if (!good) {
        hn_board_interlock(b, true, now);
        if (b) {
            b->power_monitored = true;
            b->power_good = false;
        }
        return;
    }
    if (!poll(b, now) || b->runtime.inhibited) return;
    b->power_monitored = true;
    b->power_good = true;
    b->power_us = b->now_us;
}

void hn_board_safety(hn_board *b, uint8_t confirmed, uint32_t now)
{
    if (confirmed != HN_SAFETY_ALL) {
        hn_board_interlock(b, true, now);
        if (b) b->safety = 0;
        return;
    }
    if (!poll(b, now) || b->runtime.inhibited) return;
    b->safety = confirmed;
    b->safety_us = b->now_us;
}

bool hn_board_service(hn_board *b, uint32_t now)
{
    return poll(b, now) && hn_runtime_service(&b->runtime, b->now_us);
}

void hn_board_interlock(hn_board *b, bool asserted, uint32_t now)
{
    if (!b) return;
    if (!identity(b).generation) {
        hn_runtime_interlock(&b->runtime, asserted, now);
        return;
    }
    if (!poll(b, now)) return;
    hn_runtime_interlock(&b->runtime, asserted, b->now_us);
    sync_ports(b);
}

void hn_board_can_error(hn_board *b, hn_fdcan_fault reason, uint32_t now)
{
    if (!poll(b, now)) return;
    const bool isolated = reason == HN_FDCAN_BUS_OFF && b->can.fault == HN_FDCAN_OK &&
                          b->runtime.armed && !b->runtime.halted && !b->runtime.inhibited &&
                          b->runtime.control.rx.active && !b->bus_off_brake_only && supplied(b);
    hn_fdcan_fail(&b->can, reason);
    // Retire the host first. Resolve local takeover before sync_ports latches
    // an unsupported stop. A failed attempt can never be promoted on retry.
    retire_io(b, HN_LEGS);
    if (isolated) hn_support_start(&b->support, &b->runtime.control, b->now_us);
    sync_ports(b);
}

static hn_fdcan_result handover(hn_board *b, const hn_frame *frame, uint64_t captured)
{
    hn_message msg;
    if (!hn_decode(frame, &msg) || msg.kind != HN_HANDOVER) {
        hn_fdcan_fail(&b->can, HN_FDCAN_FORMAT);
        fault(b, HN_LEGS);
        request_catch(b);
        return HN_FDCAN_FAULT;
    }
    hn_runtime *r = &b->runtime;
    // A duplicate cannot refresh a local timeout or restart a cancelled hold.
    if (r->halted) return HN_FDCAN_FILTERED;
    hn_control *c = &r->control;
    const uint32_t confirmed = msg.seq;
    const bool boundary = r->armed && !r->inhibited && hn_same_identity(msg.identity, identity(b)) &&
        captured >= b->armed_us && captured >= c->last_callback_us &&
        b->can.fault == HN_FDCAN_OK && !b->can.count && !b->can.stop_pending &&
        !c->busy && c->rx.active && !c->rx.ready && !c->rx.next_part &&
        confirmed && confirmed == c->confirmed && confirmed == c->rx.accepted &&
        confirmed == c->rx.highest_seq && c->motion.answered == HN_ALL_AXES;
    // Revoke before generating any local target. Even a stale or mismatched
    // handover cannot renew walking, rebind, or upgrade a previous stop.
    hn_control_host_stop(c, b->now_us);
    hn_runtime_watch(r, b->now_us);
    // The handover itself cannot qualify the local safety inputs.
    if (!supplied(b)) hn_runtime_interlock(r, true, b->now_us);
    const bool held = boundary && !r->inhibited && hn_support_start(&b->support, c, b->now_us);
    sync_ports(b);
    if (held) return HN_FDCAN_HANDOVER;
    request_catch(b);
    return HN_FDCAN_FAULT;
}

hn_result hn_board_process(hn_board *b, uint32_t now)
{
    if (!poll(b, now) || b->runtime.halted || b->can.fault) return HN_BLOCKED;
    while (b->can.count || b->can.stop_pending) {
        hn_frame frame;
        const hn_fdcan_result status = hn_fdcan_pop(&b->can, &frame, b->now_us);
        if (status != HN_FDCAN_QUEUED && status != HN_FDCAN_STOP) {
            fault(b, HN_LEGS);
            return HN_BLOCKED;
        }
        b->can.tx_pending = false;
        const hn_result result = hn_runtime_receive(&b->runtime, &frame, b->now_us);
        sync_ports(b);
        if (result != HN_OK || b->runtime.halted) return result;
    }
    return HN_OK;
}

hn_fdcan_result hn_board_push(hn_board *b, const hn_fdcan_packet *packet,
                              uint32_t captured, uint32_t now)
{
    if (!poll(b, now)) return HN_FDCAN_FAULT;
    const bool local = b->support.active && b->runtime.control.stop == HN_HOST_STOP;
    if (b->runtime.halted && !local) return HN_FDCAN_FAULT;
    uint64_t us;
    if (!timestamp(b, captured, &us)) {
        hn_board_can_error(b, HN_FDCAN_CLOCK, now);
        return HN_FDCAN_FAULT;
    }
    const hn_fdcan_result result = hn_fdcan_push(&b->can, packet, us, b->now_us);
    if (result == HN_FDCAN_HANDOVER) return handover(b, &packet->frame, us);
    if (result == HN_FDCAN_FAULT) fault(b, HN_LEGS);
    if (local) {
        // Keep the priority stop path alive even though the host receiver is
        // retired. No queued heartbeat or target may regain authority.
        if (result == HN_FDCAN_STOP) abort_support(b);
        hn_fdcan_purge(&b->can);
        return result == HN_FDCAN_QUEUED ? HN_FDCAN_FILTERED : result;
    }
    if (result == HN_FDCAN_STOP) {
        if (hn_board_process(b, now) != HN_OK) return HN_FDCAN_FAULT;
    } else if (result == HN_FDCAN_QUEUED) {
        if (b->runtime.armed && us < b->armed_us) {
            hn_board_can_error(b, HN_FDCAN_CLOCK, now);
            return HN_FDCAN_FAULT;
        }
        // FIFO latency cannot turn an overlapping target into a later grant.
        // Include delayed callbacks captured before the last axis completed.
        const hn_control *c = &b->runtime.control;
        if (b->runtime.armed && packet->frame.id >= HN_FDCAN_COMMAND) {
            hn_message msg;
            // Enforce the maximum lease at capture. The IF-12 receiver
            // independently checks expiry at foreground processing time.
            if (c->busy || c->rx.ready || us < c->last_callback_us ||
                !hn_decode(&packet->frame, &msg) || msg.kind != HN_CMD ||
                msg.body.cmd.deadline_ms > us / 1000 + HN_MAX_TTL_MS) {
                fault(b, HN_LEGS);
                return HN_FDCAN_FAULT;
            }
        }
        // Retire any sequence seen before the local grant immediately. A
        // foreground task cannot later drain it as an authorized group.
        if (!b->runtime.armed && hn_board_process(b, now) != HN_OK) return HN_FDCAN_FILTERED;
    }
    return result;
}

bool hn_board_begin(hn_board *b, uint32_t now)
{
    if (!poll(b, now) || b->can.count || b->can.fault) return false;
    const bool ok = hn_runtime_begin(&b->runtime, b->now_us);
    if (ok) b->can.tx_pending = false;
    sync_ports(b);
    return ok;
}

bool hn_board_stage(hn_board *b, uint32_t seq, uint32_t now)
{
    if (!poll(b, now) || b->can.fault) return false;
    hn_frame frames[1 + HN_LEGS];
    b->can.tx_pending = false;
    if (!hn_runtime_report(&b->runtime, seq, b->now_us, frames)) return false;
    if (hn_fdcan_stage(&b->can, frames, b->now_us)) return true;
    fault(b, HN_LEGS);
    return false;
}

bool hn_board_deliver(hn_board *b, hn_frame out[1 + HN_LEGS], uint32_t now)
{
    if (!out) return false;
    memset(out, 0, (1 + HN_LEGS) * sizeof(*out));
    if (!poll(b, now) || b->can.fault) return false;
    const bool ok = hn_fdcan_deliver(&b->can, out, b->now_us);
    if (b->can.fault) fault(b, HN_LEGS);
    return ok;
}

bool hn_board_take(hn_board *b, hn_uart_id port, bool brake, uint32_t now, hn_transmission *out)
{
    if (out) *out = (hn_transmission){0};
    if (!poll(b, now) || !out || !b->armed_us || !supplied(b) || b->support.active) return false;
    const unsigned leg = hn_uart_leg(identity(b), port);
    if (leg >= HN_LEGS) {
        fault(b, leg);
        return false;
    }
    if (b->uart[leg].phase != HN_UART_IDLE) return false;
    hn_transmission tx;
    if (!hn_runtime_take(&b->runtime, leg, brake, b->now_us, &tx)) {
        sync_ports(b);
        return false;
    }
    if (!hn_uart_start(&b->uart[leg], port, &tx, b->now_us)) {
        // No physical dispatch on a descriptor admission failure.
        hn_round *round = brake ? &b->runtime.control.brake : &b->runtime.control.motion;
        round->sent &= (uint16_t)~(1u << tx.ticket.slot);
        round->sent_us[tx.ticket.slot] = 0;
        fault(b, leg);
        return false;
    }
    *out = tx;
    return true;
}

hn_partial hn_board_partial(const hn_board *b)
{
    hn_partial p = {0};
    if (!b || !b->runtime.halted) return p;
    const hn_control *c = &b->runtime.control;
    const hn_support *s = &b->support;
    p.motor_errors = c->motor_errors;
    p.brake_timeout = c->brake_timeout;
    p.brake_valid = c->brake.answered & ~c->brake_failed;
    p.affected = c->brake_failed | s->timeout_mask;
    if (c->failed_slot < HN_AXES) p.affected |= (uint16_t)(1u << c->failed_slot);
    if (s->phase == HN_SUPPORT_ABORTED && s->failed_slot < HN_AXES) {
        p.affected |= (uint16_t)(1u << s->failed_slot);
        if (s->motor_fault) p.motor_errors |= (uint16_t)(1u << s->failed_slot);
    }
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        const unsigned axes = 7u << (3*leg);
        if ((p.brake_timeout & b->brake_tc & ~c->brake_seen & axes) == axes)
            p.silent_legs |= (uint8_t)(1u << leg);
    }
    p.complete = c->brake.sent == HN_ALL_AXES &&
                 (c->brake.answered | c->brake_failed) == HN_ALL_AXES;
    p.catch_requested = b->catch_requested;
    p.requested_us = b->requested_us;
    return p;
}

uint8_t hn_board_protect(hn_board *b, uint32_t now, hn_transmission out[HN_LEGS])
{
    if (!out) return 0;
    memset(out, 0, sizeof(*out) * HN_LEGS);
    if (!poll(b, now) || !b->runtime.halted || b->runtime.inhibited || b->support.active) return 0;
    uint8_t dispatched = 0;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
        if (hn_board_take(b, hn_uart_route(identity(b), leg), true, now, &out[leg]))
            dispatched |= (uint8_t)(1u << leg);
    return dispatched;
}

bool hn_board_support_take(hn_board *b, hn_uart_id port, uint32_t now, hn_transmission *out)
{
    if (out) *out = (hn_transmission){0};
    if (!poll(b, now) || !out || !supplied(b) || !b->support.active) return false;
    hn_support *s = &b->support;
    hn_round *r = &s->round;
    const unsigned leg = hn_uart_leg(identity(b), port);
    if (leg >= HN_LEGS) {
        abort_support(b);
        return false;
    }
    if (!r->sent || r->answered == HN_ALL_AXES) {
        if (r->sent && b->now_us - r->started_us < HN_SUPPORT_PERIOD_US) return false;
        // A new round must start with every lane quiet, including the
        // explicit post-fault purge. No partial targets are reusable.
        for (unsigned j = 0; j < HN_LEGS; ++j)
            if (!hn_serial_ready(&b->runtime.bus[j], b->now_us)) return false;
        if (!hn_support_prepare(s, &b->runtime.control, b->now_us)) {
            abort_support(b);
            return false;
        }
    }
    hn_serial *bus = &b->runtime.bus[leg];
    if (!hn_serial_ready(bus, b->now_us) || b->uart[leg].phase != HN_UART_IDLE) return false;
    const unsigned end = 3*leg + 3;
    unsigned i = 3*leg;
    while (i < end && (r->sent & (1u << i))) ++i;
    if (i == end) return false;
    const unsigned left = end - i;
    const hn_identity id = identity(b);
    hn_transmission tx = {.ticket = {id, r->seq, (uint8_t)i, HN_MOTOR_FOC},
                          .bus = hn_lookup_axis(id.board, id.config, i)->bus};
    memcpy(tx.bytes, s->commands[i], sizeof tx.bytes);
    if (b->now_us + left*HN_WIRE_US + (left-1)*HN_TURN_US >= r->started_us + HN_GROUP_US ||
        !hn_serial_start(bus, tx.ticket, b->now_us) ||
        !hn_uart_start(&b->uart[leg], port, &tx, b->now_us)) {
        abort_support(b);
        return false;
    }
    r->sent |= (uint16_t)(1u << i);
    r->sent_us[i] = b->now_us;
    *out = tx;
    return true;
}

hn_uart_result hn_board_irq(hn_board *b, hn_uart_id port, hn_ticket ticket,
                            hn_uart_irq irq, uint32_t now)
{
    if (!poll(b, now) || b->runtime.inhibited) return HN_UART_FAULT;
    const unsigned leg = hn_uart_leg(identity(b), port);
    if (leg >= HN_LEGS) {
        fault(b, leg);
        return HN_UART_FAULT;
    }
    const hn_uart_result result = !hn_same_identity(ticket.identity, identity(b)) || ticket.slot/3 == leg ?
        hn_uart_event(&b->uart[leg], port, ticket, irq, b->now_us) : HN_UART_FAULT;
    if (result == HN_UART_OK && irq == HN_UART_TC && ticket.mode == HN_MOTOR_BRAKE)
        b->brake_tc |= (uint16_t)(1u << ticket.slot);
    if (result == HN_UART_FAULT) fault(b, leg);
    return result;
}

hn_serial_result hn_board_rx(hn_board *b, hn_uart_id port, hn_ticket ticket,
                              uint32_t captured, const uint8_t *data, size_t length,
                              bool last, bool error, uint32_t now)
{
    // The runtime classifies an arriving response exactly at the deadline
    // separately from a silent timeout. Do not tick away that evidence first.
    if (!stamp(b, now) || b->runtime.inhibited) return HN_SERIAL_FAULT;
    if (b->support.active && (!poll(b, now) || !b->support.active)) return HN_SERIAL_FAULT;
    const unsigned leg = hn_uart_leg(identity(b), port);
    const hn_identity id = identity(b);
    const bool old_boot = ticket.identity.host_boot && ticket.identity.mcu_boot &&
        (ticket.identity.host_boot != id.host_boot || ticket.identity.mcu_boot != id.mcu_boot);
    // A previous boot's capture counter can be in a different epoch. In a
    // drain we still measure silence from this event's local dequeue time.
    uint64_t us = b->now_us;
    if (leg >= HN_LEGS || (!old_boot && (ticket.slot/3 != leg || !timestamp(b, captured, &us)))) {
        fault(b, leg);
        return HN_SERIAL_FAULT;
    }
    if (old_boot && !b->runtime.bus[leg].draining) {
        poll(b, now);
        return HN_SERIAL_STALE;
    }
    hn_uart *u = &b->uart[leg];
    const hn_serial *s = &b->runtime.bus[leg];
    // A byte captured at the deadline proves activity, never success. The
    // timer may already have retired this ticket into its drain at that tick.
    if ((s->active || s->draining) && s->ticket.mode == HN_MOTOR_BRAKE && !old_boot && length &&
        (b->brake_tc & (1u << s->ticket.slot)) && us >= s->sent_us && us - s->sent_us <= HN_REPLY_US)
        b->runtime.control.brake_seen |= (uint16_t)(1u << s->ticket.slot);
    // Leave exact-deadline classification to the runtime. No response can
    // complete at or after that boundary, whatever its capture time.
    if (s->active && b->now_us - s->sent_us < HN_REPLY_US) {
        if (u->phase == HN_UART_IDLE) {
            fault(b, leg);
            return HN_SERIAL_FAULT;
        }
        const hn_uart_result state = hn_uart_chunk(u, port, ticket, length, us);
        if (state == HN_UART_STALE) {
            poll(b, now);
            return HN_SERIAL_STALE;
        }
        if (state == HN_UART_FAULT) {
            fault(b, leg);
            return HN_SERIAL_FAULT;
        }
    }
    if (b->support.active) {
        hn_serial_result result = hn_serial_rx(&b->runtime.bus[leg], ticket, us, data, length,
                                               last, error, b->now_us);
        if (result == HN_SERIAL_COMPLETE && !hn_support_reply(&b->support, id, s, b->now_us))
            result = HN_SERIAL_FAULT;
        if (result == HN_SERIAL_FAULT || result == HN_SERIAL_TIMEOUT) abort_support(b);
        sync_ports(b);
        return result;
    }
    const hn_serial_result result = hn_runtime_rx(&b->runtime, leg, ticket, us, data, length,
                                                  last, error, b->now_us);
    b->can.tx_pending = false;
    sync_ports(b);
    return result;
}
