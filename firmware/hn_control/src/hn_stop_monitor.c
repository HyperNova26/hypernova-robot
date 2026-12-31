// SPDX-License-Identifier: Apache-2.0
#include "hn_stop_monitor.h"

#include <math.h>

_Static_assert((HN_STOP_DWELL - 1) * HN_STOP_STEP_US == 500000, "expected 0.5 s dwell");
_Static_assert(HN_STOP_SAMPLES <= UINT16_MAX, "sample counter overflow");

static bool observing(const hn_stop_monitor *m)
{
    return m && (m->state == HN_STOP_PENDING || m->state == HN_STOP_SUPPORTED);
}

static hn_stop_state fail(hn_stop_monitor *m, hn_stop_state reason)
{
    m->fault_latched = true;
    m->confirmed_us = 0;
    m->consecutive = 0;
    m->state = reason;
    return reason;
}

bool hn_stop_begin(hn_stop_monitor *m, uint64_t request_us, uint32_t generation,
                   bool normal_hold)
{
    if (!m || m->state != HN_STOP_IDLE || !generation ||
        request_us > UINT64_MAX - HN_STOP_WINDOW_US) return false;
    *m = (hn_stop_monitor){.request_us = request_us, .generation = generation,
                           .state = HN_STOP_PENDING, .fault_latched = !normal_hold};
    return true;
}

hn_stop_state hn_stop_observe(hn_stop_monitor *m, const hn_stop_sample *s, uint64_t now_us)
{
    if (!observing(m)) return m ? m->state : HN_STOP_INVALID;
    if (!s || !s->valid || s->us != now_us || m->samples >= HN_STOP_SAMPLES ||
        now_us != m->request_us + (uint64_t)m->samples * HN_STOP_STEP_US ||
        s->axes != 0xfff || s->feet > 0xf ||
        !isfinite(s->speed_xy) || s->speed_xy < 0 || !isfinite(s->vz) ||
        !isfinite(s->wx) || !isfinite(s->wy) || !isfinite(s->wz))
        return fail(m, HN_STOP_INVALID);

    bool settled = s->feet == 0xf && s->speed_xy < 0.02 && fabs(s->vz) < 0.02 &&
                   fabs(s->wx) < 0.05 && fabs(s->wy) < 0.05 && fabs(s->wz) < 0.05;
    for (unsigned i = 0; i < 12; ++i) {
        if (!isfinite(s->dq[i])) return fail(m, HN_STOP_INVALID);
        if (fabs(s->dq[i]) > 0.02) settled = false;
    }
    ++m->samples;
    m->fault_latched |= s->fault;
    if (s->trunk_contact || s->self_contact || !s->in_limits)
        return fail(m, HN_STOP_UNSAFE);

    // A tentative confirmation is revoked on any subsequent motion or loss of support.
    m->consecutive = settled ? m->consecutive + 1 : 0;
    if (m->consecutive == HN_STOP_DWELL) m->confirmed_us = now_us;
    if (!settled) m->confirmed_us = 0;
    m->state = m->consecutive >= HN_STOP_DWELL ? HN_STOP_SUPPORTED : HN_STOP_PENDING;
    if (m->samples == HN_STOP_SAMPLES && m->state != HN_STOP_SUPPORTED)
        return fail(m, HN_STOP_TIMEOUT);
    return m->state;
}

bool hn_stop_restart(hn_stop_monitor *m, uint64_t now_us, uint32_t new_generation,
                     bool local_clear)
{
    if (!observing(m)) return false;
    // A stale or reversed clock permanently invalidates this observation window.
    uint64_t elapsed = now_us - m->request_us;
    uint64_t next = (uint64_t)m->samples * HN_STOP_STEP_US;
    if (now_us < m->request_us || elapsed > HN_STOP_WINDOW_US || elapsed > next ||
        elapsed + HN_STOP_STEP_US < next) {
        fail(m, HN_STOP_INVALID);
        return false;
    }
    if (m->state != HN_STOP_SUPPORTED || m->samples != HN_STOP_SAMPLES ||
        m->fault_latched || !local_clear || new_generation <= m->generation) return false;
    m->state = HN_STOP_CONSUMED;
    return true;
}
