// SPDX-License-Identifier: Apache-2.0
#include "hn_mapping.h"

_Static_assert(HN_LEGS == 4 && HN_AXES == 3 * HN_LEGS, "HYPER leg layout");

typedef struct {
    hn_uart_id port;
    hn_axis_mapping axes[3];
} leg_mapping;

typedef struct {
    uint32_t config;
    leg_mapping legs[HN_LEGS];
} board_mapping;

// Derive the UART ID and its diagnostic name from the same fixture entry.
// FL, FR, RL, RR. Signs and offsets are synthetic, never hardware calibration.
#define LEG(bus, sign) {HN_##bus, {{#bus, 0, sign, sign, 633}, \
                                   {#bus, 1, sign, 2 * (sign), 633}, \
                                   {#bus, 2, sign, 3 * (sign), 633}}}

#if defined(HN_L3_OBSERVER) || defined(HN_L3_SIM_DRIVE)
// Logical order of the four test connectors. Keep synthetic calibration out
// of physical builds. Only the isolated emulator uses command frames.
static const board_mapping l3 = {
#ifdef HN_L3_SIM_DRIVE
    HN_CONFIG_L3_SIM,
#else
    HN_CONFIG_L3,
#endif
    {LEG(UART4, 1), LEG(USART1, -1), LEG(USART3, 1), LEG(UART5, -1)}
};
#else
static const board_mapping pcba = {
    HN_CONFIG_PCBA, {LEG(USART2, 1), LEG(USART3, -1), LEG(UART4, 1), LEG(UART5, -1)}
};
static const board_mapping r7 = {
    HN_CONFIG_R7, {LEG(UART4, 1), LEG(USART1, -1), LEG(USART3, 1), LEG(UART5, -1)}
};
#endif
#undef LEG

static const board_mapping *lookup_board(uint8_t board)
{
#ifdef HN_L3_OBSERVER
    if (board == HN_L3) return &l3;
#elif defined(HN_L3_SIM_DRIVE)
    if (board == HN_L3_SIM) return &l3;
#else
    if (board == HN_PCBA) return &pcba;
    if (board == HN_R7) return &r7;
#endif
    return NULL;
}

uint32_t hn_board_config(uint8_t board)
{
    const board_mapping *map = lookup_board(board);
    return map ? map->config : 0;
}

const hn_axis_mapping *hn_lookup_axis(uint8_t board, uint32_t config, size_t slot)
{
    const board_mapping *map = lookup_board(board);
    if (!map || config != map->config || slot >= HN_AXES) return NULL;
    return &map->legs[slot / 3].axes[slot % 3];
}

hn_uart_id hn_uart_route(hn_identity identity, unsigned leg)
{
    const board_mapping *map = lookup_board(identity.board);
    if (!map || identity.config != map->config || leg >= HN_LEGS) return HN_UART_NONE;
    return map->legs[leg].port;
}

unsigned hn_uart_leg(hn_identity identity, hn_uart_id id)
{
    const board_mapping *map = lookup_board(identity.board);
    if (!map || identity.config != map->config || id == HN_UART_NONE) return HN_LEGS;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
        if (map->legs[leg].port == id) return leg;
    return HN_LEGS;
}
