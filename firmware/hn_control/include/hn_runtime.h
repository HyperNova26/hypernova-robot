// SPDX-License-Identifier: Apache-2.0
#ifndef HN_RUNTIME_H
#define HN_RUNTIME_H

#include "hn_serial.h"

#ifdef __cplusplus
extern "C" {
#endif

// One SIM MCU per instance. Serialized events with a common monotonic clock.
// No peripheral access, threads, dynamic allocation or automatic rearm.
enum { HN_SERVICE_US = 1000, HN_WATCHDOG_US = 2 * HN_SERVICE_US };

typedef struct {
    hn_control control;
    hn_serial bus[HN_LEGS];
    uint64_t now_us, serviced_us, tripped_us;
    bool armed, halted, watchdog, clock_fault, inhibited;
} hn_runtime;

// Zero-init before a new boot. The transport must acknowledge actual purge of
// all four channels before the supervisor can grant the one local startup.
bool hn_runtime_boot(hn_runtime *r, hn_identity identity, uint64_t now_us);
bool hn_runtime_flushed(hn_runtime *r, unsigned leg, uint64_t now_us);
bool hn_runtime_arm(hn_runtime *r, bool local_clear, uint64_t now_us);

// Only the completed foreground service can feed the watchdog. Schedule watch
// independently even while the foreground is frozen. Neither is a real IWDG.
void hn_runtime_watch(hn_runtime *r, uint64_t now_us);
bool hn_runtime_service(hn_runtime *r, uint64_t now_us);
void hn_runtime_interlock(hn_runtime *r, bool asserted, uint64_t now_us);
// A failed peripheral revokes motion. Pass HN_LEGS for a non-UART fault.
void hn_runtime_io_fault(hn_runtime *r, unsigned leg, uint64_t now_us);
hn_result hn_runtime_receive(hn_runtime *r, const hn_frame *frame, uint64_t now_us);
bool hn_runtime_begin(hn_runtime *r, uint64_t now_us);
// On success, dispatch immediately. Never enqueue a returned frame for reuse.
bool hn_runtime_take(hn_runtime *r, unsigned leg, bool brake, uint64_t now_us, hn_transmission *out);
hn_serial_result hn_runtime_rx(hn_runtime *r, unsigned leg, hn_ticket captured, uint64_t received_us,
                               const uint8_t *data, size_t length, bool last, bool error, uint64_t now_us);
bool hn_runtime_report(hn_runtime *r, uint32_t seq, uint64_t now_us, hn_frame out[1 + HN_LEGS]);

#ifdef __cplusplus
}
#endif
#endif
