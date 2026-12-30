// SPDX-License-Identifier: Apache-2.0
#include "hn_mapping.h"

// Simulation fixtures maintained independently of the host's profile generator.
#define LEFT(bus)  {bus, 0,  1,  1, 633}, {bus, 1,  1,  2, 633}, {bus, 2,  1,  3, 633}
#define RIGHT(bus) {bus, 0, -1, -1, 633}, {bus, 1, -1, -2, 633}, {bus, 2, -1, -3, 633}

static const hn_axis_mapping pcba[] = {
    LEFT("USART2"), RIGHT("USART3"), LEFT("UART4"), RIGHT("UART5")
};
static const hn_axis_mapping r7[] = {
    LEFT("UART4"), RIGHT("USART1"), LEFT("USART3"), RIGHT("UART5")
};

_Static_assert(sizeof pcba / sizeof pcba[0] == HN_AXES, "PCBA slot count");
_Static_assert(sizeof r7 / sizeof r7[0] == HN_AXES, "R7 slot count");

const hn_axis_mapping *hn_lookup_axis(uint8_t board, uint32_t config, size_t slot)
{
    if (slot >= HN_AXES) return NULL;
    if (board == HN_PCBA && config == HN_CONFIG_PCBA) return &pcba[slot];
    if (board == HN_R7 && config == HN_CONFIG_R7) return &r7[slot];
    return NULL;
}
