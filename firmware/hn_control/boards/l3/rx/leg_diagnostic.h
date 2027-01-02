// SPDX-License-Identifier: Apache-2.0
#ifndef HN_LEG_DIAGNOSTIC_H
#define HN_LEG_DIAGNOSTIC_H

#if !defined(HN_L3_LEG_DIAGNOSTIC) || !defined(HN_L3_OBSERVER)
#error "Only the isolated single-leg observer may include this file"
#endif
#include "hn_l3_feedback.h"

enum { HN_LEG_AXES = 3 };

// Private memory ABI of the simulation fixture. No 12-axis record, status,
// authorization or command can be constructed from a single leg.
typedef struct {
    uint32_t state, mask, sequence, raw_inputs;
    hn_feedback_axis axes[HN_LEG_AXES];
    uint16_t reserved;
} hn_leg_result;

typedef struct {
    hn_bench_rx lane;
    uint64_t now_us, first_us, captures[HN_LEG_AXES];
    hn_feedback_axis axes[HN_LEG_AXES];
    uint32_t mask, sequence;
    bool active;
} hn_leg_receiver;

// Selector is supplied out of band before OPEN. Zero means unconfigured.
// An invalid event stops the register poller until reset.
void hn_leg_step(hn_leg_receiver *r, const hn_l3_event *e, uint32_t boot_id,
                 uint32_t selector, uint32_t inputs, hn_leg_result *out);
#endif
