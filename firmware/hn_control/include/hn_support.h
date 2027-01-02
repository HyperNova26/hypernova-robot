// SPDX-License-Identifier: Apache-2.0
#ifndef HN_SUPPORT_H
#define HN_SUPPORT_H

#include "hn_serial.h"

#ifdef __cplusplus
extern "C" {
#endif

// M30 SIM only. No host input or policy callback can set a recovery target.
// These phases describe commanded posture, never a physical support verdict.
typedef enum {
    HN_SUPPORT_OFF, HN_SUPPORT_SETTLE, HN_SUPPORT_LOWER, HN_SUPPORT_HOLD,
    HN_SUPPORT_ABORTED, HN_SUPPORT_INHIBITED
} hn_support_phase;

enum { HN_SUPPORT_PERIOD_US = 20000, HN_SUPPORT_FRESH_US = 22000, HN_POWER_FRESH_US = 2000 };

typedef struct {
    bool active;
    hn_support_phase phase;
    // Keep the primary stop reason in hn_control. These refer exclusively
    // to a subsequent fault on the local stop path.
    hn_motor_result detail;
    uint16_t timeout_mask, motor_fault;
    uint8_t failed_slot;
    hn_round round;
    uint32_t completed;
    uint64_t first_us;
    uint64_t observed_us[HN_AXES];
    uint64_t sample_start_us[HN_AXES];
    hn_feedback_axis samples[HN_AXES];
    int16_t anchor[HN_AXES], rate[HN_AXES];
    uint8_t commands[HN_AXES][HN_MOTOR_TX_LEN];
} hn_support;

// Internal trajectory and feedback checks. Only hn_board owns dispatch,
// the local power observation, the timer, and selection of the fault path.
bool hn_support_start(hn_support *s, const hn_control *c, uint64_t now);
bool hn_support_current(const hn_support *s, uint64_t now);
bool hn_support_prepare(hn_support *s, hn_control *c, uint64_t now);
bool hn_support_reply(hn_support *s, hn_identity id, const hn_serial *bus, uint64_t now);

#ifdef __cplusplus
}
#endif
#endif
