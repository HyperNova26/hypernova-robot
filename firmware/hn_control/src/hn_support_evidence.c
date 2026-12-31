// SPDX-License-Identifier: Apache-2.0
#include "hn_support_evidence.h"
#include "hn_sim_guard.h"

hn_support_evidence hn_support_assess(const hn_board *b, uint64_t now)
{
    hn_support_evidence e = {0};
    if (!b || !b->runtime.halted) return e;

    const hn_runtime *r = &b->runtime;
    const hn_control *c = &r->control;
    const hn_support *s = &b->support;
    const hn_partial p = hn_board_partial(b);
    e.fault_axes = p.affected | p.motor_errors;
    if (s->phase != HN_SUPPORT_OFF && s->failed_slot < HN_AXES)
        e.fault_axes |= (uint16_t)(1u << s->failed_slot);
    e.state = HN_EVIDENCE_INHIBITED;

    // The catch output has no engagement feedback. Neither an elapsed delay
    // nor twelve valid brake replies prove independent physical support.
    if (now < b->now_us || b->timer_fault || r->clock_fault || r->watchdog ||
        r->inhibited || c->interlocked || r->armed || c->rx.bound || c->rx.active ||
        c->stop == HN_RUN || b->now_us < r->serviced_us || now - r->serviced_us >= HN_WATCHDOG_US ||
        !b->power_good || b->now_us < b->power_us || now - b->power_us >= HN_POWER_FRESH_US ||
        p.catch_requested || e.fault_axes || c->motor_fault) return e;

    if (!s->active) {
        if (s->phase == HN_SUPPORT_OFF) e.state = HN_EVIDENCE_UNKNOWN;
        return e;
    }
    if ((c->stop != HN_IO_FAULT && c->stop != HN_HOST_STOP) ||
        s->detail != HN_MOTOR_OK || s->motor_fault || c->brake.sent ||
        (s->phase != HN_SUPPORT_SETTLE && s->phase != HN_SUPPORT_LOWER &&
         s->phase != HN_SUPPORT_HOLD)) return e;

    const hn_round *round = &s->round;
    bool quiet = s->phase == HN_SUPPORT_HOLD && s->completed &&
                 round->sent == HN_ALL_AXES && round->answered == HN_ALL_AXES;
    hn_target measured[HN_AXES] = {0};
    for (unsigned i = 0; i < HN_AXES; ++i) {
        const uint16_t bit = (uint16_t)(1u << i);
        const hn_feedback_axis *v = &s->samples[i];
        if (s->observed_us[i] && s->observed_us[i] <= b->now_us &&
            now - s->observed_us[i] < HN_SUPPORT_FRESH_US)
            e.fresh_axes |= bit;
        if (v->fault) e.fault_axes |= bit;
        measured[i] = (hn_target){v->q_mrad, v->dq_mrad_s, v->tau_mNm, 0, 0};
        // Match the 0.02 rad/s joint criterion of the independent SIM scorer.
        if (v->dq_mrad_s < -20 || v->dq_mrad_s > 20 ||
            round->reply_us[i] != s->observed_us[i] || round->reply_us[i] < round->started_us)
            quiet = false;
    }
    if (e.fresh_axes != HN_ALL_AXES || e.fault_axes || !hn_support_current(s, now) ||
        !hn_sim_targets_valid(measured)) return e;
    e.state = quiet ? HN_EVIDENCE_QUIET : HN_EVIDENCE_STABILIZING;
    return e;
}
