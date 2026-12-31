// SPDX-License-Identifier: Apache-2.0
#include "hn_sim_guard.h"
#include "hn_sim_limits.h"

_Static_assert(sizeof(position_mrad) / sizeof(position_mrad[0]) == HN_AXES,
               "IF-12 slot count mismatch");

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
