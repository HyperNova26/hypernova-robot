// SPDX-License-Identifier: Apache-2.0
#ifndef HN_BOARD_H
#define HN_BOARD_H

#include "hn_fdcan.h"
#include "hn_runtime.h"
#include "hn_uart.h"
#include "hn_support.h"

#ifdef __cplusplus
extern "C" {
#endif

// One zero-initialized SIM instance per boot. A single event owner supplies
// snapshots of a free-running 32-bit, 1 MHz counter to every entry point.
// No HAL, registers, DMA buffers shared with hardware, or physical endpoints.
typedef struct {
    hn_runtime runtime;
    hn_fdcan can;
    hn_uart uart[HN_LEGS];  // FL, FR, RL, RR
    hn_support support;
    uint64_t now_us, armed_us, power_us;
    uint64_t requested_us;
    uint16_t brake_tc;  // Per-axis proof that the UART finished transmitting.
    bool catch_requested;
    bool power_monitored;  // Sticky. False only in SIM before the first sample.
    bool power_good;       // Last accepted level, not proof of freshness.
    bool timer_fault, halt_seen, inhibit_seen;
} hn_board;

// SIM-only evidence. A timeout affects one slot. Only three independent
// silent brake windows after confirmed transmissions can mark a whole leg
// unresponsive. Neither mask proves a cable break or physical support.
typedef struct {
    uint16_t affected, motor_errors, brake_timeout, brake_valid;
    uint8_t silent_legs;
    bool complete, catch_requested;
    uint64_t requested_us;
} hn_partial;

hn_partial hn_board_partial(const hn_board *b);
// Poll all lanes once. A set bit means dispatch out[leg] immediately.
uint8_t hn_board_protect(hn_board *b, uint32_t now, hn_transmission out[HN_LEGS]);

bool hn_board_boot(hn_board *b, hn_identity id, uint32_t now);
bool hn_board_flushed(hn_board *b, hn_uart_id port, uint32_t now);
bool hn_board_arm(hn_board *b, bool local_clear, uint32_t now);
// Independent synchronous SIM rail sample, unknown at boot. The first good
// sample commits this boot to sampling at intervals strictly < HN_POWER_FRESH_US.
// A low level or expiry latches inhibit, including during motion and braking.
// No late sample can restore authority. Never-sampled legacy comparisons may
// run host commands but cannot enter local posture control.
void hn_board_power(hn_board *b, bool good, uint32_t now);
// Synchronous SIM event, separate from IF-12 CUT. Always retire host motion.
// True only if local posture control took over at a confirmed group boundary.
bool hn_board_host_stop(hn_board *b, hn_identity id, uint32_t confirmed, uint32_t now);
// Local-only stop trajectory after bus-off or a controlled handover.
bool hn_board_support_take(hn_board *b, hn_uart_id port, uint32_t now, hn_transmission *out);
void hn_board_watch(hn_board *b, uint32_t now);
bool hn_board_service(hn_board *b, uint32_t now);
void hn_board_interlock(hn_board *b, bool asserted, uint32_t now);

// ISR model. STOP bypasses the FIFO and is handled synchronously. Other
// accepted IDs wait for process(); QUEUED alone never authorizes a dispatch.
hn_fdcan_result hn_board_push(hn_board *b, const hn_fdcan_packet *packet,
                              uint32_t captured, uint32_t now);
void hn_board_can_error(hn_board *b, hn_fdcan_fault reason, uint32_t now);
hn_result hn_board_process(hn_board *b, uint32_t now);
bool hn_board_begin(hn_board *b, uint32_t now);
bool hn_board_stage(hn_board *b, uint32_t seq, uint32_t now);
bool hn_board_deliver(hn_board *b, hn_frame out[1 + HN_LEGS], uint32_t now);

// A successful take starts one transmission. The IRQ and RX callbacks carry
// its original ticket. Never reconstruct it from the current motor ID.
bool hn_board_take(hn_board *b, hn_uart_id port, bool brake, uint32_t now, hn_transmission *out);
hn_uart_result hn_board_irq(hn_board *b, hn_uart_id port, hn_ticket ticket,
                            hn_uart_irq irq, uint32_t now);
hn_serial_result hn_board_rx(hn_board *b, hn_uart_id port, hn_ticket ticket,
                              uint32_t captured, const uint8_t *data, size_t length,
                              bool last, bool error, uint32_t now);

#ifdef __cplusplus
}
#endif
#endif
