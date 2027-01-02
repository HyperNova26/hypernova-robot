// SPDX-License-Identifier: Apache-2.0
// Host check only. Compile with one generated header and the current IF-12 mapping.
#include "hn_uart.h"
#include <stdio.h>

_Static_assert(HN_PIN_SCHEMA == 1 && HN_PIN_RX_ONLY && !HN_PIN_REAL_ALLOWED, "SIM only");
_Static_assert(HN_LEGS == 4 && HN_AXES == 12, "unexpected leg layout");
_Static_assert(HN_PIN_ESTOP == HN_PIN_UNKNOWN && HN_PIN_CONTACTOR_OPEN == HN_PIN_UNKNOWN,
               "unverified inputs cannot establish safety");

int main(void)
{
    const hn_identity id = {.board = HN_PIN_BOARD, .config = HN_PIN_CONFIG};
    const hn_uart_id ports[HN_LEGS] = HN_PIN_UARTS;
    const uint8_t rx[HN_LEGS] = HN_PIN_RX;
    if (hn_board_config(id.board) != id.config) return 1;
    printf("%u %u", (unsigned)id.board, (unsigned)id.config);
    for (unsigned i = 0; i < HN_LEGS; ++i) {
        hn_uart lane = {.id = ports[i]};
        hn_uart_cancel(&lane);
        if (lane.de || lane.phase != HN_UART_IDLE || rx[i] == HN_PIN_UNKNOWN ||
            hn_uart_route(id, i) != ports[i] || hn_uart_leg(id, ports[i]) != i) return 2;
        printf(" %u", (unsigned)ports[i]);
    }
    return 0;
}
