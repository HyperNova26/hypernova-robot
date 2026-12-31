// SPDX-License-Identifier: Apache-2.0
#ifndef HN_SIM_GUARD_H
#define HN_SIM_GUARD_H

#include "hn_link.h"

#ifdef __cplusplus
extern "C" {
#endif

// SIM only. Full IF-12 group, FL/FR/RL/RR, three joint-side targets per leg.
bool hn_sim_targets_valid(const hn_target axes[HN_AXES]);

#ifdef __cplusplus
}
#endif
#endif
