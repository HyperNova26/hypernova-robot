// SPDX-License-Identifier: Apache-2.0
#ifndef HN_STOP_MONITOR_H
#define HN_STOP_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// SIM only. One independent observer per stop, synchronized simulation clock.
enum {
    HN_STOP_STEP_US = 1250, HN_STOP_WINDOW_US = 5000000,
    HN_STOP_DWELL = 401, HN_STOP_SAMPLES = HN_STOP_WINDOW_US / HN_STOP_STEP_US + 1
};

typedef enum {
    HN_STOP_IDLE, HN_STOP_PENDING, HN_STOP_SUPPORTED, HN_STOP_UNSAFE,
    HN_STOP_INVALID, HN_STOP_TIMEOUT, HN_STOP_CONSUMED
} hn_stop_state;

typedef struct {
    uint64_t us;
    double speed_xy, vz, wx, wy, wz, dq[12];  // m/s and rad/s
    uint16_t axes;  // fresh joint observations, FL/FR/RL/RR
    uint8_t feet;   // four contact bits
    // Include any intervening physics substeps in the limit and collision checks.
    bool valid, in_limits, trunk_contact, self_contact, fault;
} hn_stop_sample;

typedef struct {
    uint64_t request_us, confirmed_us, last_us;  // Last observation or restart check.
    uint32_t generation;
    uint16_t samples, consecutive;
    hn_stop_state state;
    // Once confirmed, a loss of support or renewed motion vetoes this window
    // even if a later dwell establishes physical support again.
    bool fault_latched;
} hn_stop_monitor;

// Zero-initialize. Only a normal controlled hold may ever qualify for restart.
bool hn_stop_begin(hn_stop_monitor *m, uint64_t request_us, uint32_t generation,
                   bool normal_hold);
// Submit the request instant and all 4000 following intervals, including the deadline.
hn_stop_state hn_stop_observe(hn_stop_monitor *m, const hn_stop_sample *s, uint64_t now_us);
// One-shot eligibility at the final sample only. Never binds a controller or sends a command.
bool hn_stop_restart(hn_stop_monitor *m, uint64_t now_us, uint32_t new_generation,
                     bool local_clear);

#ifdef __cplusplus
}
#endif
#endif
