// SPDX-License-Identifier: Apache-2.0
#ifndef HN_UART_H
#define HN_UART_H

#include "hn_control.h"

#ifdef __cplusplus
extern "C" {
#endif

// One memory-only half-duplex lane per leg. No HAL, registers or pin numbers.
typedef enum { HN_UART_NONE, HN_USART1, HN_USART2, HN_USART3, HN_UART4, HN_UART5 } hn_uart_id;
typedef enum { HN_UART_IDLE, HN_UART_TX, HN_UART_WAIT_TC, HN_UART_RX } hn_uart_phase;
typedef enum { HN_UART_DMA_DONE, HN_UART_TC, HN_UART_ERROR } hn_uart_irq;
typedef enum { HN_UART_OK, HN_UART_STALE, HN_UART_FAULT } hn_uart_result;

// 4 Mbps 8N1 fixture. Memory transfer ends when byte 17 enters the shifter.
enum { HN_UART_DMA_US = 40, HN_UART_TC_US = 43 };

typedef struct {
    hn_transmission tx;
    uint64_t sent_us, tc_us, last_us;
    hn_uart_id id;
    hn_uart_phase phase;
    bool de;
    uint8_t used;
} hn_uart;

// Resolve only the pinned hn_link board/config mappings. Invalid results
// are HN_UART_NONE in the forward direction and HN_LEGS in reverse.
hn_uart_id hn_uart_route(hn_identity identity, unsigned leg);
unsigned hn_uart_leg(hn_identity identity, hn_uart_id id);

// Zero-init. Keep a copy of the dispatch ticket with each IRQ. Driver-enable
// stays asserted through DMA_DONE until the UART transmission-complete event.
bool hn_uart_start(hn_uart *u, hn_uart_id id, const hn_transmission *tx, uint64_t now_us);
hn_uart_result hn_uart_event(hn_uart *u, hn_uart_id id, hn_ticket captured,
                             hn_uart_irq irq, uint64_t captured_us);
hn_uart_result hn_uart_chunk(hn_uart *u, hn_uart_id id, hn_ticket captured,
                             size_t length, uint64_t received_us);
// Only OK permits forwarding a chunk to hn_runtime_rx with its original
// ticket and timestamp. A stale callback never changes the active lane.
// FAULT drops DE and clears this lane. The caller also revokes the runtime.
// Cancel after a complete RX, stop, timeout or explicit peripheral purge.
void hn_uart_cancel(hn_uart *u);

#ifdef __cplusplus
}
#endif
#endif
