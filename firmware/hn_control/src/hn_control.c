// SPDX-License-Identifier: Apache-2.0
// SIM only. The caller owns the event loop, monotonic clock and memory transport.
#include "hn_control.h"
#include "hn_sim_guard.h"
#include "hn_sim_limits.h"

#include <string.h>

_Static_assert(HN_AXES == 3 * HN_LEGS && HN_AXES < 16, "expected four 3-axis buses");
_Static_assert(3 * (HN_REPLY_US + HN_TURN_US) < HN_GROUP_US, "impossible round budget");

static uint16_t bit(unsigned slot) { return (uint16_t)(1u << slot); }
static uint32_t ms(uint64_t us) { return (uint32_t)(us / 1000u); }
static bool clock_valid(uint64_t us) { return us / 1000u <= UINT32_MAX; }

static const hn_axis_mapping *mapping(const hn_control *c, unsigned slot)
{
    return hn_lookup_axis(c->rx.identity.board, c->rx.identity.config, slot);
}

static void halt(hn_control *c, hn_stop_reason reason, unsigned slot)
{
    if (c->stop != HN_RUN) return;  // Keep the first cause, including on delayed callbacks.
    c->stop = reason;
    c->stopped_us = c->now_us;
    c->failed_slot = (uint8_t)slot;
    c->busy = false;
    hn_block(&c->rx);
    memset(c->commands, 0, sizeof(c->commands));
}

static bool advance(hn_control *c, uint64_t us, unsigned arriving)
{
    if (!c || !c->rx.identity.generation) return false;
    if (!clock_valid(us) || us < c->now_us) {
        halt(c, HN_TIME_FAULT, HN_NO_AXIS);
        return false;
    }
    c->now_us = us;
    if (c->stop != HN_RUN) {
        const hn_round *b = &c->brake;
        const uint16_t pending = b->sent & ~(b->answered | c->brake_failed | c->brake_cancelled);
        for (unsigned i = 0; i < HN_AXES; ++i)
            if ((pending & bit(i)) && us - b->sent_us[i] >= HN_REPLY_US) {
                c->brake_timeout |= bit(i);
                c->brake_failed |= bit(i);
            }
        return true;
    }
    hn_tick(&c->rx, ms(us));
    if (!c->rx.bound) {
        halt(c, HN_LINK_FAULT, HN_NO_AXIS);
        return true;
    }
    if (c->busy) {
        const hn_round *r = &c->motion;
        unsigned first = HN_NO_AXIS;
        for (unsigned i = 0; i < HN_AXES; ++i) {
            if ((r->sent & ~r->answered & bit(i)) && us - r->sent_us[i] >= HN_REPLY_US &&
                (first == HN_NO_AXIS || r->sent_us[i] < r->sent_us[first])) first = i;
        }
        if (first != HN_NO_AXIS)
            halt(c, first == arriving ? HN_LATE_REPLY : HN_NO_REPLY, first);
        else if (us - r->started_us >= HN_GROUP_US)
            halt(c, HN_GROUP_TIMEOUT, HN_NO_AXIS);
    }
    return true;
}

void hn_control_tick(hn_control *c, uint64_t us)
{
    advance(c, us, HN_NO_AXIS);
}

void hn_control_host_stop(hn_control *c, uint64_t us)
{
    if (advance(c, us, HN_NO_AXIS)) halt(c, HN_HOST_STOP, HN_NO_AXIS);
}

void hn_control_io_fault(hn_control *c, unsigned slot, uint64_t us)
{
    const unsigned i = slot < HN_AXES ? slot : HN_NO_AXIS;
    if (advance(c, us, i)) halt(c, HN_IO_FAULT, i);
}

void hn_control_set_interlock(hn_control *c, bool asserted, uint64_t us)
{
    if (!c) return;
    const bool changed = asserted != c->interlocked;
    if (asserted) c->interlocked = true;
    if (c->rx.identity.generation) {
        if (!advance(c, us, HN_NO_AXIS)) return;
        if (asserted) {
            // The runtime drains outstanding UARTs on inhibit. Preserve
            // completed deadlines, but never time out an interrupted window,
            // even if the button is released before the next poll.
            c->brake_cancelled |= c->brake.sent & ~(c->brake.answered | c->brake_failed);
            halt(c, HN_INTERLOCK, HN_NO_AXIS);
        }
    } else {
        if (!clock_valid(us) || us < c->now_us) return;
        c->now_us = us;
    }
    if (changed) c->interlock_change_us = us;
    c->interlocked = asserted;
}

static bool needs_brake(const hn_control *c)
{
    return c->motion.sent || c->confirmed;
}

static bool bind_session(hn_control *c, hn_identity id, uint64_t us)
{
    if (!c || !clock_valid(us) || us < c->now_us || c->rx.bound || c->interlocked ||
        id.generation <= c->rx.identity.generation) return false;
    if (needs_brake(c) && (c->brake.answered != HN_ALL_AXES || c->brake_failed ||
                            us - c->last_callback_us < HN_REPLY_US))
        return false;
    if (!hn_bind_checked(&c->rx, id, ms(us), hn_sim_targets_valid)) return false;
    c->now_us = us;
    c->stopped_us = 0;
    c->stop = HN_RUN;
    c->detail = HN_MOTOR_OK;
    c->failed_slot = HN_NO_AXIS;
    c->brake_failed = c->motor_fault = c->confirmed = 0;
    c->brake_timeout = c->brake_seen = c->brake_cancelled = c->motor_errors = 0;
    c->busy = false;
    c->motion = c->brake = (hn_round){0};
    memset(c->last_seq, 0, sizeof(c->last_seq));
    memset(c->last_us, 0, sizeof(c->last_us));
    memset(c->sample_start_us, 0, sizeof(c->sample_start_us));
    memset(c->measured, 0, sizeof(c->measured));
    memset(c->confirmed_q, 0, sizeof(c->confirmed_q));
    return true;
}

bool hn_control_bind(hn_control *c, hn_identity id, uint64_t us)
{
    return c && !c->rx.identity.generation && bind_session(c, id, us);
}

bool hn_control_rearm(hn_control *c, hn_identity id, uint64_t us,
                      hn_recovery *proof, bool local_clear)
{
    if (!c || !proof || !hn_same_identity(proof->observed, c->rx.identity)) return false;
    hn_stop_monitor *assessment = &proof->monitor;
    if (c->stop == HN_RUN || c->rx.bound || c->interlocked ||
        !clock_valid(us) || us < c->now_us || assessment->request_us <= c->stopped_us ||
        assessment->request_us <= c->interlock_change_us ||
        assessment->generation != c->rx.identity.generation) return false;
    hn_identity current = c->rx.identity;
    current.generation = id.generation;
    if (!hn_same_identity(current, id)) return false;
    if (needs_brake(c) && (c->brake.answered != HN_ALL_AXES || c->brake_failed ||
            assessment->request_us < c->last_callback_us + HN_REPLY_US)) return false;
    if (!hn_stop_restart(assessment, us, id.generation, local_clear)) return false;
    return bind_session(c, id, us);
}

hn_result hn_control_receive(hn_control *c, const hn_frame *frame, uint64_t us)
{
    if (!advance(c, us, HN_NO_AXIS) || c->stop != HN_RUN) return HN_BLOCKED;
    hn_result result = hn_receive(&c->rx, frame, ms(us));
    if (!c->rx.bound) halt(c, result == HN_OK ? HN_CUT : HN_LINK_FAULT, HN_NO_AXIS);
    return result;
}

// Decode the *encoded* rotor angle without rounding it back to IF-12 mrad.
// SDK scale 6.28318 rad/turn, signed Q15 counts, common synthetic gear 633/100.
// Return joint milliradians multiplied by (32768 * 633).
static int64_t wire_angle(const uint8_t *frame, const hn_axis_mapping *axis)
{
    uint32_t raw = 0;
    for (unsigned j = 0; j < 4; ++j) raw |= (uint32_t)frame[7 + j] << (8 * j);
    const int64_t counts = raw > INT32_MAX ? (int64_t)raw - INT64_C(4294967296) : raw;
    return axis->direction * (counts * 628318 - (int64_t)axis->zero_mrad * 3276800);
}

bool hn_control_encode(hn_control *c, const hn_target targets[HN_AXES],
                       uint8_t frames[HN_AXES][HN_MOTOR_TX_LEN])
{
    if (!c || !frames || !hn_sim_targets_valid(targets)) return false;
    const int64_t scale = INT64_C(32768) * 633;
    int64_t hip = 0;
    for (unsigned i = 0; i < HN_AXES; ++i) {
        const hn_axis_mapping *a = mapping(c, i);
        c->detail = hn_motor_encode(a, HN_MOTOR_FOC, &targets[i], frames[i]);
        if (c->detail != HN_MOTOR_OK) {
            halt(c, HN_WIRE_LIMIT, i);
            return false;
        }
        const int64_t q = wire_angle(frames[i], a);
        if (i == 0 || i == 3) hip = i == 0 ? q : -q;
        if (q < scale * position_mrad[i][0] || q > scale * position_mrad[i][1] ||
            ((i == 1 || i == 4) &&
             THIGH_SCALE * q + HIP_SCALE * (hip > 0 ? hip : 0) > scale * FRONT_BOUND)) {
            halt(c, HN_WIRE_LIMIT, i);
            return false;
        }
    }
    return true;
}

bool hn_control_begin(hn_control *c, uint64_t us)
{
    if (!advance(c, us, HN_NO_AXIS) || c->stop != HN_RUN || c->busy || !c->rx.ready)
        return false;
    if (c->confirmed && us - c->last_callback_us < HN_TURN_US) return false;
    if (us + HN_GROUP_US > (uint64_t)c->rx.ready_until * 1000) {
        halt(c, HN_GROUP_TIMEOUT, HN_NO_AXIS);
        return false;
    }
#ifdef HN_L3_SIM_DRIVE
    if (!c->confirmed && (c->rx.accepted != 1 || !hn_sim_bootstrap_valid(c->rx.queued))) {
        halt(c, HN_WIRE_LIMIT, HN_NO_AXIS);
        return false;
    }
#endif
    if (!hn_control_encode(c, c->rx.queued, c->commands)) {
        halt(c, HN_WIRE_LIMIT, HN_NO_AXIS);
        return false;
    }
    if (!hn_apply(&c->rx, ms(us))) return false;
    c->motion = (hn_round){.seq = c->rx.applied, .started_us = us};
    c->busy = true;
    return true;
}

static bool take(hn_control *c, unsigned leg, uint64_t us, hn_transmission *out, bool brake)
{
    if (!out) return false;
    *out = (hn_transmission){0};
    if (!advance(c, us, HN_NO_AXIS) || leg >= HN_LEGS) return false;
    if (brake) {
        if (c->stop == HN_RUN || !needs_brake(c) || us - c->stopped_us < HN_REPLY_US)
            return false;
    } else if (!c->busy || c->stop != HN_RUN) return false;
    hn_round *r = brake ? &c->brake : &c->motion;
    unsigned i = 3 * leg;
    const unsigned end = i + 3;
    while (i < end && (r->sent & bit(i))) ++i;
    if (i == end) return false;
    if (i > 3 * leg) {
        if (r->answered & bit(i - 1)) {
            if (us - r->reply_us[i - 1] < HN_TURN_US) return false;
        } else if (!brake || us - r->sent_us[i - 1] < HN_REPLY_US) return false;
    }
    const hn_axis_mapping *a = mapping(c, i);
    if (brake) {
        if (hn_motor_encode(a, HN_MOTOR_BRAKE, NULL, out->bytes) != HN_MOTOR_OK) return false;
        if (!r->sent) r->started_us = us;
    } else {
        // Allow for all remaining exchanges on this half-duplex bus.
        const unsigned left = end - i;
        if (us + left * HN_WIRE_US + (left - 1) * HN_TURN_US >= r->started_us + HN_GROUP_US) {
            halt(c, HN_GROUP_TIMEOUT, i);
            return false;
        }
        memcpy(out->bytes, c->commands[i], HN_MOTOR_TX_LEN);
    }
    out->bus = a->bus;
    out->ticket = (hn_ticket){c->rx.identity, r->seq, (uint8_t)i,
                             brake ? HN_MOTOR_BRAKE : HN_MOTOR_FOC};
    r->sent |= bit(i);
    r->sent_us[i] = us;
    return true;
}

bool hn_control_take(hn_control *c, unsigned leg, uint64_t us, hn_transmission *out)
{
    return take(c, leg, us, out, false);
}

bool hn_control_brake(hn_control *c, unsigned leg, uint64_t us, hn_transmission *out)
{
    return take(c, leg, us, out, true);
}

bool hn_control_reply(hn_control *c, unsigned leg, hn_ticket ticket,
                      const uint8_t *data, size_t length, uint64_t us)
{
    const unsigned i = ticket.slot;
    if (!advance(c, us, i)) return false;
    c->last_callback_us = us;
    if (!hn_same_identity(ticket.identity, c->rx.identity)) return false;
    const bool brake = c->stop != HN_RUN;
    hn_round *r = brake ? &c->brake : &c->motion;
    if (i >= HN_AXES || i / 3 != leg || ticket.seq != r->seq ||
        ticket.mode != (brake ? HN_MOTOR_BRAKE : HN_MOTOR_FOC) || !(r->sent & bit(i))) {
        halt(c, HN_MISMATCH, i < HN_AXES ? i : HN_NO_AXIS);
        return false;
    }
    if (brake && ((c->brake_failed | c->brake_cancelled) & bit(i))) return false;
    if (r->answered & bit(i)) {
        if (brake) c->brake_failed |= bit(i);
        halt(c, HN_DUPLICATE, i);
        return false;
    }
    if (us - r->sent_us[i] < HN_WIRE_US) {
        if (brake) c->brake_failed |= bit(i);
        halt(c, HN_EARLY_REPLY, i);
        return false;
    }
    if (us - r->sent_us[i] >= HN_REPLY_US) return false;
    hn_feedback_axis sample;
    hn_motor_result result = hn_motor_decode(mapping(c, i), ticket.mode, data, length, &sample);
    // A valid brake acknowledgement proves receipt only. It cannot qualify
    // posture, and a displaced joint must not prevent braking other axes.
    // The SIM snapshots each joint at TX completion, a fixed wire time
    // after dispatch. Use that axis's dispatch interval, never callback delay.
    if (!brake && result == HN_MOTOR_OK &&
        (!hn_sim_measurement_valid(i, &sample) ||
         (c->last_seq[i] && !hn_sim_travel_valid(c->measured[i].q_mrad, sample.q_mrad,
                                                  c->sample_start_us[i], r->sent_us[i]))))
        result = HN_MOTOR_RANGE;
    if (result != HN_MOTOR_OK) {
        if (result == HN_MOTOR_FAULT) c->motor_errors |= bit(i);
        if (brake) c->brake_failed |= bit(i);
        else {
            c->detail = result;
            if (result == HN_MOTOR_FAULT) c->motor_fault = sample.fault;
            halt(c, HN_BAD_REPLY, i);
        }
        return false;
    }
    r->answered |= bit(i);
    r->reply_us[i] = us;
    if (!brake) {
        c->measured[i] = sample;
        c->last_seq[i] = r->seq;
        c->last_us[i] = us;
        c->sample_start_us[i] = r->sent_us[i];
        if (r->answered == HN_ALL_AXES) {
            for (unsigned j = 0; j < HN_AXES; ++j) c->confirmed_q[j] = c->rx.output[j].q_mrad;
            c->confirmed = r->seq;
            c->busy = false;
        }
    }
    return true;
}

bool hn_control_report(hn_control *c, uint32_t seq, uint64_t us, hn_frame out[1 + HN_LEGS])
{
    if (!out) return false;
    memset(out, 0, (1 + HN_LEGS) * sizeof(*out));
    if (!advance(c, us, HN_NO_AXIS) || !seq || c->busy) return false;
    hn_message m = {.identity = c->rx.identity, .kind = HN_STATUS, .seq = seq};
    m.body.status = (hn_status){.mcu_ms = ms(us), .accepted = c->rx.accepted,
        .applied = c->confirmed, .rejection = c->rx.rejection,
        .fault_bits = (c->stop == HN_RUN || c->stop == HN_CUT) &&
                      !c->interlocked && !c->brake_failed && !c->brake_cancelled ? 0u : 1u};
    if (!hn_encode(&m, out)) return false;
    const bool valid = c->stop == HN_RUN && c->confirmed && !c->busy &&
                       c->motion.answered == HN_ALL_AXES;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        hn_message f = {.identity = c->rx.identity, .kind = HN_FB, .seq = seq, .part = (uint8_t)leg};
        // A heartbeat cannot refresh any measurement. Stamp the whole group
        // conservatively at dispatch. Partial replies stay in diagnostics only.
        f.body.fb.mcu_ms = valid ? ms(c->motion.started_us) : ms(us);
        if (valid) {
            f.body.fb.valid = 7;
            memcpy(f.body.fb.axes, c->measured + 3 * leg, sizeof(f.body.fb.axes));
        } else if (c->failed_slot / 3 == leg) {
            f.body.fb.axes[c->failed_slot % 3].fault = c->motor_fault;
        }
        if (!hn_encode(&f, &out[leg + 1])) return false;
    }
    return true;
}
