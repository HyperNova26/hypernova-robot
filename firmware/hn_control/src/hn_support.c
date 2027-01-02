// SPDX-License-Identifier: Apache-2.0
// SIM only. Locally generated low stance after motion authority is retired.
#include "hn_support.h"
#include "hn_sim_guard.h"

#include <string.h>

static bool observed(const hn_feedback_axis samples[HN_AXES])
{
    hn_target measured[HN_AXES] = {0};
    for (unsigned i = 0; i < HN_AXES; ++i) {
        const hn_feedback_axis *v = &samples[i];
        if (v->fault) return false;
        measured[i] = (hn_target){v->q_mrad, v->dq_mrad_s, v->tau_mNm, 0, 0};
    }
    return hn_sim_targets_valid(measured);
}

bool hn_support_start(hn_support *s, const hn_control *c, uint64_t now)
{
    if (!s || !c || s->phase != HN_SUPPORT_OFF ||
        (c->stop != HN_IO_FAULT && c->stop != HN_HOST_STOP) ||
        c->interlocked || c->rx.bound || c->failed_slot != HN_NO_AXIS || !c->confirmed ||
        c->brake.sent || c->motor_fault || c->rx.highest_seq == UINT32_MAX ||
        !observed(c->measured)) return false;
    for (unsigned i = 0; i < HN_AXES; ++i) {
        if (c->last_seq[i] != c->confirmed || now < c->last_us[i] ||
            now - c->last_us[i] >= HN_SUPPORT_FRESH_US) return false;
    }
    memcpy(s->anchor, c->confirmed_q, sizeof s->anchor);
    memcpy(s->samples, c->measured, sizeof s->samples);
    memcpy(s->observed_us, c->last_us, sizeof s->observed_us);
    memcpy(s->sample_start_us, c->sample_start_us, sizeof s->sample_start_us);
    s->round.seq = c->rx.highest_seq;
    s->failed_slot = HN_NO_AXIS;
    s->first_us = now;
    s->phase = HN_SUPPORT_SETTLE;
    s->active = true;
    return true;
}

bool hn_support_current(const hn_support *s, uint64_t now)
{
    const hn_round *r = &s->round;
    if (!s->active || now < s->first_us) return false;
    if (!r->sent && now - s->first_us >= HN_GROUP_US) return false;
    if (r->sent && r->answered != HN_ALL_AXES && now - r->started_us >= HN_GROUP_US)
        return false;
    for (unsigned i = 0; i < HN_AXES; ++i) {
        if (now < s->observed_us[i] || now - s->observed_us[i] >= HN_SUPPORT_FRESH_US ||
            ((r->sent & ~r->answered & (1u << i)) && now - r->sent_us[i] >= HN_REPLY_US))
            return false;
    }
    return true;
}

// Integer smoothstep, zero slope at both ends. Saturate before multiplying
// so the duration of a powered hold never affects the arithmetic.
static int blend(int delta, uint32_t step, int duration)
{
    if (step >= (uint32_t)duration) return delta;
    const int j = (int)step, denom = duration*duration*duration;
    const int n = delta*j*j*(3*duration-2*j);
    return (n + (n < 0 ? -denom/2 : denom/2)) / denom;
}

bool hn_support_prepare(hn_support *s, hn_control *c, uint64_t now)
{
    if (!hn_support_current(s, now) || s->round.seq == UINT32_MAX ||
        (s->round.sent && (s->round.answered != HN_ALL_AXES ||
                           now - s->round.started_us < HN_SUPPORT_PERIOD_US))) return false;
    const uint32_t j = s->completed;
    // FL, FR, RL, RR in joint-output milliradians. No caller-provided pose.
    static const int nominal[] = {100,800,-1500, -100,800,-1500, 100,1000,-1500, -100,1000,-1500};
    static const int lower[] = {-20,55,-140, 20,55,-140};
    hn_target targets[HN_AXES];
    for (unsigned i = 0; i < HN_AXES; ++i) {
        const int rate = (s->rate[i] + s->samples[i].dq_mrad_s) / 2;
        s->rate[i] = (int16_t)rate;
        const int limited = rate > 1000 ? 1000 : rate < -1000 ? -1000 : rate;
        const int damping = j && (rate > 55 || rate < -55) ? limited / 25 : 0;
        // Preserve the anchor on entry. With valid local feedback, unload
        // a compressed front thigh before its 1200 mrad limit. The correction
        // is bounded and cannot override the measured or encoded pose guards.
        const bool front_thigh = i == 1 || i == 4;
        const int excess = j && front_thigh ? s->samples[i].q_mrad - 1110 : 0;
        const int relief = excess > 60 ? 120 : excess > 0 ? 2 * excess : 0;
        const int q = s->anchor[i] + blend(nominal[i] - s->anchor[i], j, 6)
                      + blend(lower[i%6], j > 18 ? j-18 : 0, 45) - damping - relief;
        targets[i] = (hn_target){(int16_t)q, 0, 0, 2500, 500};
    }
    if (!hn_control_encode(c, targets, s->commands)) return false;
    s->phase = j < 18 ? HN_SUPPORT_SETTLE : j < 63 ? HN_SUPPORT_LOWER : HN_SUPPORT_HOLD;
    s->round = (hn_round){.seq = s->round.seq + 1, .started_us = now};
    return true;
}

bool hn_support_reply(hn_support *s, hn_identity id, const hn_serial *bus, uint64_t now)
{
    hn_round *r = &s->round;
    const hn_ticket t = bus->ticket;
    const unsigned i = t.slot;
    if (!hn_support_current(s, now) || !hn_same_identity(id, t.identity) ||
        t.seq != r->seq || t.mode != HN_MOTOR_FOC || i >= HN_AXES ||
        !(r->sent & (1u << i)) || (r->answered & (1u << i)) ||
        now - r->sent_us[i] < HN_WIRE_US) return false;
    hn_feedback_axis sample;
    s->detail = hn_motor_decode(hn_lookup_axis(id.board, id.config, i), t.mode, bus->bytes,
                                sizeof bus->bytes, &sample);
    if (s->detail == HN_MOTOR_OK &&
        !hn_sim_travel_valid(s->samples[i].q_mrad, sample.q_mrad, s->sample_start_us[i], r->sent_us[i]))
        s->detail = HN_MOTOR_RANGE;
    if (s->detail != HN_MOTOR_OK) {
        s->failed_slot = (uint8_t)i;
        if (s->detail == HN_MOTOR_FAULT) s->motor_fault = sample.fault;
        return false;
    }
    s->samples[i] = sample;
    if (!observed(s->samples)) {
        s->detail = HN_MOTOR_RANGE;
        s->failed_slot = (uint8_t)i;
        return false;
    }
    s->observed_us[i] = now;
    s->sample_start_us[i] = r->sent_us[i];
    r->answered |= (uint16_t)(1u << i);
    r->reply_us[i] = now;
    if (r->answered == HN_ALL_AXES) ++s->completed;
    return true;
}
