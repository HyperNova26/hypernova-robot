// SPDX-License-Identifier: Apache-2.0
#ifndef HN_SUPPORT_EVIDENCE_H
#define HN_SUPPORT_EVIDENCE_H

#include "hn_board.h"

#ifdef __cplusplus
extern "C" {
#endif

// SIM MCU observations only. QUIET describes one complete local HOLD round
// within the joint speed threshold. It says nothing about feet or trunk.
typedef enum {
    HN_EVIDENCE_UNKNOWN, HN_EVIDENCE_STABILIZING, HN_EVIDENCE_QUIET, HN_EVIDENCE_INHIBITED
} hn_evidence_state;

typedef struct {
    hn_evidence_state state;
    uint16_t fresh_axes, fault_axes;  // Local feedback timestamps and known axis faults.
    bool support_confirmed, restart_allowed;  // Both always false with these inputs.
} hn_support_evidence;

// Read-only snapshot, using the board's extended monotonic clock. Never polls,
// dispatches, acknowledges a passive catch, clears a fault or rearms.
hn_support_evidence hn_support_assess(const hn_board *b, uint64_t now_us);

#ifdef __cplusplus
}
#endif
#endif
