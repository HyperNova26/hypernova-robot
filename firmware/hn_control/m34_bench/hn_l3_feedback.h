// SPDX-License-Identifier: Apache-2.0
#ifndef HN_L3_FEEDBACK_H
#define HN_L3_FEEDBACK_H

#include "hn_bench_rx.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { HN_L3_OPEN = 1, HN_L3_DMA, HN_L3_TICK };
enum { HN_L3_WAITING = 1, HN_L3_COMPLETE, HN_L3_REJECT };
enum {
    HN_L3_PERIOD_US = 20000, HN_L3_SAMPLE_US = 500,
    HN_L3_RECORD_BYTES = 80,
    HN_L3_GROUP_BYTES = (1 + HN_LEGS) * HN_L3_RECORD_BYTES
};

// One completed passive RX descriptor or a clock observation. The DMA
// binding epoch and capture time belong to the producing adapter.
typedef struct hn_l3_event {
    uint32_t config, revision, host_boot, mcu_boot, generation, epoch, captured_us, now_us;
    uint8_t op, leg, port, pin, length, error, isolated, enables;
    uint8_t telegram[HN_MOTOR_RX_LEN];
} hn_l3_event;

typedef struct hn_l3_result {
    uint32_t state, mask, sequence, raw_inputs;
    uint8_t capture[HN_L3_GROUP_BYTES];
} hn_l3_result;

// One caller-owned, zero-initialized receiver per MCU boot. The axes are
// private assembly state and may be incomplete. Use only a COMPLETE capture.
typedef struct hn_l3_feedback {
    hn_bench_rx lanes[HN_LEGS];
    hn_feedback_axis axes[HN_AXES];
    uint64_t last_us, sample_us, captured[HN_AXES];
    uint32_t epoch, generation, mask, sequence;
    bool active, clock_set;
} hn_l3_feedback;

// Overwrites out on every event. A rejected session cannot be resumed by
// individual packets. Only OPEN with a newer epoch and generation can bind.
void hn_l3_feedback_step(hn_l3_feedback *rx, const hn_l3_event *e, uint32_t boot_id,
                         uint32_t raw_inputs, hn_l3_result *out);

#ifdef __cplusplus
}
#endif
#endif
