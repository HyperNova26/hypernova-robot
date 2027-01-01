// SPDX-License-Identifier: Apache-2.0
#ifndef HN_SIM_SAFETY_H
#define HN_SIM_SAFETY_H

#include "hn_board.h"

// Test fixture only. Both simulated sensors report a fresh healthy sample.
static inline void hn_sim_supply(hn_board *b, uint32_t now)
{
    hn_board_power(b, true, now);
    hn_board_safety(b, HN_SAFETY_ALL, now);
}

#endif
