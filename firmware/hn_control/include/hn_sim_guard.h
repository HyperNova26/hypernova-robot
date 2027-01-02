// SPDX-License-Identifier: Apache-2.0
#ifndef HN_SIM_GUARD_H
#define HN_SIM_GUARD_H

#include "hn_link.h"

#ifdef __cplusplus
extern "C" {
#endif

// SIM only. Full IF-12 group, FL/FR/RL/RR, three joint-side targets per leg.
bool hn_sim_targets_valid(const hn_target axes[HN_AXES]);
#ifdef HN_L3_SIM_DRIVE
// Only the pinned SIM reference stance may precede the first observation.
bool hn_sim_bootstrap_valid(const hn_target axes[HN_AXES]);
#endif
// Joint measurements use the model envelope, not the target or support pose.
bool hn_sim_measurement_valid(unsigned slot, const hn_feedback_axis *sample);
bool hn_sim_travel_valid(int16_t previous, int16_t position, uint64_t before_us, uint64_t now_us);

#ifdef __cplusplus
}
#endif
#endif
