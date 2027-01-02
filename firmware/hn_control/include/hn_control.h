// SPDX-License-Identifier: Apache-2.0
#ifndef HN_CONTROL_H
#define HN_CONTROL_H

#include "hn_motor.h"
#include "hn_receiver.h"
#include "hn_stop_monitor.h"

#ifdef __cplusplus
extern "C" {
#endif

// M22 SIM only. Single event loop, monotonic microseconds. No HAL or device I/O.
enum {
    HN_ALL_AXES = (1u << HN_AXES) - 1u, HN_NO_AXIS = 255,
    HN_WIRE_US = 83, HN_REPLY_US = 250, HN_GROUP_US = 1000, HN_TURN_US = 5
};

typedef enum {
    HN_RUN = 0, HN_CUT, HN_INTERLOCK, HN_LINK_FAULT, HN_TIME_FAULT,
    HN_WIRE_LIMIT, HN_GROUP_TIMEOUT, HN_NO_REPLY, HN_LATE_REPLY,
    HN_EARLY_REPLY, HN_DUPLICATE, HN_MISMATCH, HN_BAD_REPLY, HN_IO_FAULT,
    HN_HOST_STOP  // SIM supervisor surrendered authority before the next group.
} hn_stop_reason;

// Capture this local identity at dispatch. Boot IDs distinguish callbacks
// even when a cold start reuses the generation and sequence numbers.
// These fields are NOT present in GO wire frames.
typedef struct {
    hn_identity identity;
    uint32_t seq;
    uint8_t slot, mode;
} hn_ticket;

typedef struct {
    hn_ticket ticket;
    const char *bus;
    uint8_t bytes[HN_MOTOR_TX_LEN];
} hn_transmission;

typedef struct {
    uint32_t seq;
    uint16_t sent, answered;
    uint64_t started_us, sent_us[HN_AXES], reply_us[HN_AXES];
} hn_round;

typedef struct {
    hn_receiver rx;
    uint64_t now_us, stopped_us, last_callback_us, interlock_change_us;
    uint32_t confirmed;
    hn_stop_reason stop;
    hn_motor_result detail;
    uint8_t failed_slot;
    uint16_t motor_fault, brake_failed;
    uint16_t motor_errors, brake_timeout, brake_seen, brake_cancelled;
    bool busy, interlocked;
    hn_round motion, brake;
    uint32_t last_seq[HN_AXES];
    uint64_t last_us[HN_AXES];
    uint64_t sample_start_us[HN_AXES];  // Per-axis dispatch, independent of RX callback latency.
    hn_feedback_axis measured[HN_AXES];
    int16_t confirmed_q[HN_AXES];  // Last complete group only, never an output grant.
    uint8_t commands[HN_AXES][HN_MOTOR_TX_LEN];
} hn_control;

// Capture the session being observed before collecting the first sample.
typedef struct {
    hn_identity observed;
    hn_stop_monitor monitor;
} hn_recovery;

// Zero-initialize. Initial binding only. Releasing an interlock never rebinds.
bool hn_control_bind(hn_control *c, hn_identity identity, uint64_t now_us);
// After a halt require a separate, locally cleared stationary assessment begun
// after shutdown and drain. The original failed stop cannot authorize recovery.
bool hn_control_rearm(hn_control *c, hn_identity identity, uint64_t now_us,
                      hn_recovery *assessment, bool local_clear);
hn_result hn_control_receive(hn_control *c, const hn_frame *frame, uint64_t now_us);
void hn_control_tick(hn_control *c, uint64_t now_us);
// Revoke in-flight work on local ingress/transport failure. No frame is credited.
void hn_control_io_fault(hn_control *c, unsigned slot, uint64_t now_us);
void hn_control_host_stop(hn_control *c, uint64_t now_us);
// A local assertion also gates initial bind and recovery after any other fault.
// Clearing it never restores authorization.
void hn_control_set_interlock(hn_control *c, bool asserted, uint64_t now_us);
// Shared by the host path and the bounded SIM-only local stop trajectory.
// Validate both joint targets and quantized rotor commands before dispatch.
bool hn_control_encode(hn_control *c, const hn_target targets[HN_AXES],
                       uint8_t frames[HN_AXES][HN_MOTOR_TX_LEN]);
bool hn_control_begin(hn_control *c, uint64_t now_us);
// Poll each leg (FL/FR/RL/RR). On true, dispatch immediately, exactly once.
// After a halt, only a separate best-effort brake sweep can be requested.
bool hn_control_take(hn_control *c, unsigned leg, uint64_t now_us, hn_transmission *out);
bool hn_control_brake(hn_control *c, unsigned leg, uint64_t now_us, hn_transmission *out);
bool hn_control_reply(hn_control *c, unsigned leg, hn_ticket ticket,
                      const uint8_t *data, size_t length, uint64_t now_us);
// IF-12 STATUS then four FB fragments at round boundaries, never mid-exchange.
// No synthetic power observations. Schedule reports on distinct millisecond ticks.
bool hn_control_report(hn_control *c, uint32_t seq, uint64_t now_us, hn_frame out[1 + HN_LEGS]);

#ifdef __cplusplus
}
#endif
#endif
