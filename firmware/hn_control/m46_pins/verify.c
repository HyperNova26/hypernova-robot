// SPDX-License-Identifier: Apache-2.0
// Host-only cross-check of the generated netlist binding and the L3 receiver.
#include "l3_pins.h"

_Static_assert(HN_PIN_SCHEMA == 1 && HN_PIN_RX_ONLY && !HN_PIN_REAL_ALLOWED, "observer only");
_Static_assert(HN_PIN_BOARD == HN_L3 && HN_PIN_CONFIG == HN_CONFIG_L3, "L3 identity");
_Static_assert(HN_PIN_ESTOP_AUX == 11 && HN_PIN_DOCK == 1 && HN_PIN_TX_EN == 18, "L3 inputs and gate");
_Static_assert(HN_PIN_CAN_RX == 28 && HN_PIN_CAN_TX == 29 && HN_PIN_CAN_STB == 31, "FDCAN2");
_Static_assert(HN_PIN_UNKNOWN == 255 && HN_PIN_RUN == HN_PIN_UNKNOWN &&
               HN_PIN_ESTOP == HN_PIN_UNKNOWN && HN_PIN_CONTACTOR_OPEN == HN_PIN_UNKNOWN &&
               HN_PIN_POWER_GOOD == HN_PIN_UNKNOWN && HN_PIN_MOTOR_VOLTAGE == HN_PIN_UNKNOWN,
               "unverified or absent feedback cannot authorize motion");

int main(void)
{
    const hn_identity id = {.board = HN_PIN_BOARD, .config = HN_PIN_CONFIG};
    const hn_uart_id ports[HN_LEGS] = HN_PIN_UARTS;
    const uint8_t rx[HN_LEGS] = HN_PIN_RX, tx[HN_LEGS] = HN_PIN_TX, de[HN_LEGS] = HN_PIN_DE;
    const uint8_t expected[HN_LEGS][3] = {{43, 42, 15}, {37, 36, 12}, {27, 26, 30}, {50, 44, 20}};
    if (hn_board_config(id.board) != id.config || hn_board_config(HN_R7) || hn_board_config(HN_PCBA))
        return 1;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        if (hn_uart_route(id, leg) != ports[leg] || hn_uart_leg(id, ports[leg]) != leg ||
            rx[leg] != expected[leg][0] || tx[leg] != expected[leg][1] || de[leg] != expected[leg][2])
            return 2;
    }
    return 0;
}
