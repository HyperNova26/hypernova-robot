// SPDX-License-Identifier: Apache-2.0
#ifndef HN_MOTOR_H
#define HN_MOTOR_H

#include "hn_mapping.h"

#ifdef __cplusplus
extern "C" {
#endif

// M22 SIM only. One GO-M8010-6 frame in memory, no bus or device access.
enum {
    HN_MOTOR_TX_LEN = 17, HN_MOTOR_RX_LEN = 16,
    HN_MOTOR_BRAKE = 0, HN_MOTOR_FOC = 1
};

typedef enum {
    HN_MOTOR_OK = 0, HN_MOTOR_INVALID, HN_MOTOR_LENGTH, HN_MOTOR_HEADER,
    HN_MOTOR_CRC, HN_MOTOR_ID, HN_MOTOR_MODE, HN_MOTOR_RANGE, HN_MOTOR_FAULT
} hn_motor_result;

#ifndef HN_L3_OBSERVER
// The caller validates the complete IF-12 group before requesting FOC.
// BRAKE requires a NULL target. On failure, a supplied buffer is zeroed.
hn_motor_result hn_motor_encode(const hn_axis_mapping *axis, uint8_t mode,
                                const hn_target *target, uint8_t frame[HN_MOTOR_TX_LEN]);
#endif

// A GO reply carries no session or sequence. The caller owns bus and timing.
// Only OK and FAULT write *out. FAULT preserves the motor error for diagnosis.
hn_motor_result hn_motor_decode(const hn_axis_mapping *axis, uint8_t expected_mode,
                                const uint8_t *frame, size_t length, hn_feedback_axis *out);

#ifdef __cplusplus
}
#endif
#endif
