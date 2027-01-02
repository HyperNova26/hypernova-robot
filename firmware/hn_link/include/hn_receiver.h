// SPDX-License-Identifier: Apache-2.0
#ifndef HN_RECEIVER_H
#define HN_RECEIVER_H

#include "hn_link.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HN_OK = 0, HN_BAD_FRAME = 1, HN_SESSION = 2, HN_ORDER = 3,
    HN_DEADLINE = 4, HN_MIXED = 5, HN_BLOCKED = 6, HN_CLOCK = 7,
    HN_DIRECTION = 8
} hn_result;

// Validate one complete, CRC-verified group in joint-output units.
typedef bool (*hn_target_validator)(const hn_target axes[HN_AXES]);

typedef struct {
    hn_identity identity;
    uint32_t now_ms, highest_seq, heartbeat_seq;
    uint32_t accepted, applied, pending_until, ready_until, active_until;
    uint16_t group_crc;
    uint8_t next_part, rejection;
    bool bound, ready, active;
    hn_target pending[HN_AXES], queued[HN_AXES], output[HN_AXES];
    hn_target_validator validator;
} hn_receiver;

// Zero-initialize before first bind. Only the local simulation harness binds.
// No frame can establish a session. Use a strictly increasing generation.
// hn_bind is for protocol-only tests. Device sessions must install their
// validator on every bind. A rejected target revokes the whole session.
bool hn_bind(hn_receiver *rx, hn_identity identity, uint32_t now_ms);
bool hn_bind_checked(hn_receiver *rx, hn_identity identity, uint32_t now_ms,
                     hn_target_validator validator);
void hn_block(hn_receiver *rx);
hn_result hn_tick(hn_receiver *rx, uint32_t now_ms);
hn_result hn_receive(hn_receiver *rx, const hn_frame *frame, uint32_t now_ms);
// Simulated control tick. Output is usable only while active and unexpired.
bool hn_apply(hn_receiver *rx, uint32_t now_ms);
bool hn_same_identity(hn_identity a, hn_identity b);

#ifdef __cplusplus
}
#endif
#endif
