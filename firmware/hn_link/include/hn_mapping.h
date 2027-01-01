// SPDX-License-Identifier: Apache-2.0
#ifndef HN_MAPPING_H
#define HN_MAPPING_H

#include <stddef.h>

#include "hn_link.h"

#ifdef __cplusplus
extern "C" {
#endif

// Synthetic IF-12 fixtures only. These values are not hardware calibrations.
typedef enum { HN_UART_NONE, HN_USART1, HN_USART2, HN_USART3, HN_UART4, HN_UART5 } hn_uart_id;

typedef struct {
    const char *bus;
    uint8_t motor_id;
    int8_t direction;
    int32_t zero_mrad;
    uint16_t gear_centi;
} hn_axis_mapping;

// Config ID for this HYPER wiring revision, or zero for an unknown board.
uint32_t hn_board_config(uint8_t board);

// FL, FR, RL, RR with hip, thigh, calf per leg. Returns NULL for an unknown
// board/config pair or slot. The returned entry has static, read-only storage.
const hn_axis_mapping *hn_lookup_axis(uint8_t board, uint32_t config, size_t slot);

// Invalid board/config or route returns HN_UART_NONE forward, HN_LEGS in reverse.
hn_uart_id hn_uart_route(hn_identity identity, unsigned leg);
unsigned hn_uart_leg(hn_identity identity, hn_uart_id id);

#ifdef __cplusplus
}
#endif
#endif
