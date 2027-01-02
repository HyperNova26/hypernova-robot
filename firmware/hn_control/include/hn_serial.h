// SPDX-License-Identifier: Apache-2.0
#ifndef HN_SERIAL_H
#define HN_SERIAL_H

#include "hn_control.h"

#ifdef __cplusplus
extern "C" {
#endif

// SIM only. One zero-initialized instance per half-duplex leg. Single owner,
// monotonic microseconds. No HAL, peripheral access or memory allocation.
typedef enum {
    HN_SERIAL_IDLE, HN_SERIAL_STALE, HN_SERIAL_PARTIAL,
    HN_SERIAL_COMPLETE, HN_SERIAL_FAULT, HN_SERIAL_TIMEOUT
} hn_serial_result;

typedef struct {
    hn_ticket ticket;
    uint64_t now_us, sent_us, received_us, quiet_us;
    uint8_t bytes[HN_MOTOR_RX_LEN], used;
    bool active, draining, flushed;
} hn_serial;

// Cold start and abort require explicit cancellation, TX/RX purge completion,
// then HN_REPLY_US of silence. A received event in drain restarts the wait.
bool hn_serial_drain(hn_serial *s, uint64_t now_us);
bool hn_serial_flushed(hn_serial *s, uint64_t now_us);
bool hn_serial_ready(const hn_serial *s, uint64_t now_us);
bool hn_serial_start(hn_serial *s, hn_ticket ticket, uint64_t now_us);
hn_serial_result hn_serial_tick(hn_serial *s, uint64_t now_us);

// Copy the dispatch ticket into the simulated DMA descriptor, and the original
// chunk completion time into its event. Never relabel queued data at dequeue.
// A GO frame alone cannot distinguish a valid delayed same-ID reply received
// on the wire inside a later request's window. The purge and bounded wire
// lifetime are assumptions to verify separately on any future real transport.
// Only COMPLETE hands s->ticket and s->bytes to hn_control_reply, exactly once.
// FAULT and TIMEOUT require another drain and explicit flush completion.
hn_serial_result hn_serial_rx(hn_serial *s, hn_ticket captured, uint64_t received_us,
                              const uint8_t *data, size_t length, bool last, bool error,
                              uint64_t now_us);

#ifdef __cplusplus
}
#endif
#endif
