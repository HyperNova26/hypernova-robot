// SPDX-License-Identifier: Apache-2.0
#include "hn_sim_guard.h"
#include "hn_sim_limits.h"

_Static_assert(sizeof(position_mrad) / sizeof(position_mrad[0]) == HN_AXES,
               "IF-12 slot count mismatch");
_Static_assert(sizeof(measured_mrad) / sizeof(measured_mrad[0]) == HN_AXES,
               "IF-12 measurement count mismatch");

#ifdef HN_L3_SIM_DRIVE
bool hn_sim_bootstrap_valid(const hn_target axes[HN_AXES])
{
    static const int16_t pose[] = HN_SIM_BOOTSTRAP_POSITION_MRAD;
    _Static_assert(sizeof pose / sizeof pose[0] == HN_AXES, "bootstrap slot count");
    if (!axes) return false;
    for (unsigned i = 0; i < HN_AXES; ++i) {
        const hn_target *a = &axes[i];
        if (a->q_mrad != pose[i] || a->dq_mrad_s || a->tau_mNm ||
            a->kp_centi != MAX_KP_CENTI || a->kd_milli != MAX_KD_MILLI) return false;
    }
    return true;
}
#endif

bool hn_sim_measurement_valid(unsigned slot, const hn_feedback_axis *v)
{
    return slot < HN_AXES && v && !v->fault &&
           v->q_mrad >= measured_mrad[slot][0] && v->q_mrad <= measured_mrad[slot][1] &&
           v->dq_mrad_s >= -MEASURED_SPEED_MRAD_S && v->dq_mrad_s <= MEASURED_SPEED_MRAD_S &&
           v->tau_mNm >= -MEASURED_EFFORT_MNM && v->tau_mNm <= MEASURED_EFFORT_MNM;
}

bool hn_sim_travel_valid(int16_t previous, int16_t position, uint64_t before_us, uint64_t now_us)
{
    if (now_us <= before_us) return false;
    const int32_t delta = (int32_t)position - previous;
    const uint64_t distance = (uint64_t)(delta < 0 ? -delta : delta) * 1000000u;
    // Both terms are nanoradians. Compute minimum time to avoid multiplying
    // an unbounded elapsed time and to retain sub-millisecond precision.
    return distance <= DELTA_ERROR_NRAD ||
           now_us - before_us >= (distance - DELTA_ERROR_NRAD + MAX_VELOCITY_MRAD_S - 1) /
                                 MAX_VELOCITY_MRAD_S;
}

bool hn_sim_targets_valid(const hn_target axes[HN_AXES])
{
    if (!axes) {
        return false;
    }
    for (unsigned i = 0; i < HN_AXES; ++i) {
        const hn_target *a = &axes[i];
        if (a->q_mrad < position_mrad[i][0] || a->q_mrad > position_mrad[i][1] ||
            a->dq_mrad_s < -MAX_VELOCITY_MRAD_S || a->dq_mrad_s > MAX_VELOCITY_MRAD_S ||
            a->tau_mNm < -MAX_EFFORT_MNM || a->tau_mNm > MAX_EFFORT_MNM ||
            a->kp_centi > MAX_KP_CENTI || a->kd_milli > MAX_KD_MILLI) {
            return false;
        }
    }
    for (unsigned i = 0; i < 6; i += 3) {
        const int32_t outward = i == 0 ? axes[i].q_mrad : -(int32_t)axes[i].q_mrad;
        const int32_t thigh = axes[i + 1].q_mrad;
        if (THIGH_SCALE * thigh + HIP_SCALE * (outward > 0 ? outward : 0) > FRONT_BOUND) {
            return false;
        }
    }
    return true;
}
