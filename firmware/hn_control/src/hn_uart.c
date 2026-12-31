// SPDX-License-Identifier: Apache-2.0
#include "hn_uart.h"

#include <string.h>

_Static_assert(HN_AXES == 3 * HN_LEGS, "expected three motors per leg");
_Static_assert(HN_UART_DMA_US == (HN_MOTOR_TX_LEN - 1) * 5 / 2 &&
               HN_UART_TC_US == (HN_MOTOR_TX_LEN * 5 + 1) / 2, "unexpected UART fixture");

static const char *const names[] = {NULL, "USART1", "USART2", "USART3", "UART4", "UART5"};

hn_uart_id hn_uart_route(hn_identity identity, unsigned leg)
{
    if (leg >= HN_LEGS) return HN_UART_NONE;
    const hn_axis_mapping *a = hn_lookup_axis(identity.board, identity.config, 3 * leg);
    if (!a || !a->bus) return HN_UART_NONE;
    for (unsigned i = 1; i < sizeof names / sizeof names[0]; ++i)
        if (strcmp(names[i], a->bus) == 0) return (hn_uart_id)i;
    return HN_UART_NONE;
}

unsigned hn_uart_leg(hn_identity identity, hn_uart_id id)
{
    if (id != HN_UART_NONE)
        for (unsigned leg = 0; leg < HN_LEGS; ++leg)
            if (hn_uart_route(identity, leg) == id) return leg;
    return HN_LEGS;
}

static bool valid(hn_ticket t)
{
    return t.identity.host_boot && t.identity.mcu_boot && t.identity.generation &&
           hn_lookup_axis(t.identity.board, t.identity.config, t.slot) &&
           ((t.mode == HN_MOTOR_FOC && t.seq) || (t.mode == HN_MOTOR_BRAKE && !t.seq));
}

bool hn_uart_start(hn_uart *u, hn_uart_id id, const hn_transmission *tx, uint64_t now)
{
    if (!u || u->phase != HN_UART_IDLE || u->de || !tx || !tx->bus || !valid(tx->ticket) ||
        id == HN_UART_NONE || now > UINT64_MAX - HN_REPLY_US) return false;
    const hn_ticket t = tx->ticket;
    const hn_axis_mapping *a = hn_lookup_axis(t.identity.board, t.identity.config, t.slot);
    if (hn_uart_route(t.identity, t.slot / 3) != id || strcmp(a->bus, tx->bus) ||
        tx->bytes[0] != 0xfe || tx->bytes[1] != 0xee ||
        tx->bytes[2] != ((t.mode << 4) | a->motor_id)) return false;
    *u = (hn_uart){.tx = *tx, .sent_us = now, .last_us = now, .id = id, .phase = HN_UART_TX, .de = true};
    u->tx.bus = a->bus;  // The caller's buffer and bus name may go out of scope.
    return true;
}

void hn_uart_cancel(hn_uart *u)
{
    if (u) *u = (hn_uart){0};
}

static hn_uart_result fault(hn_uart *u)
{
    hn_uart_cancel(u);
    return HN_UART_FAULT;
}

static hn_uart_result check(hn_uart *u, hn_uart_id id, hn_ticket t, uint64_t us)
{
    if (!u) return HN_UART_FAULT;
    if (u->phase == HN_UART_IDLE) return HN_UART_STALE;
    const hn_ticket active = u->tx.ticket;
    if (!valid(t)) return fault(u);
    // A reboot can change both the timer epoch and the UART assignment.
    if (t.identity.host_boot != active.identity.host_boot ||
        t.identity.mcu_boot != active.identity.mcu_boot) return HN_UART_STALE;
    if (id != u->id) return fault(u);
    if (!hn_same_identity(t.identity, active.identity) || t.seq != active.seq ||
        t.slot != active.slot || t.mode != active.mode) {
        // Same-boot callbacks need evidence that they predate the new transfer.
        return us < u->sent_us ? HN_UART_STALE : fault(u);
    }
    if (us < u->last_us || us - u->sent_us >= HN_REPLY_US) return fault(u);
    return HN_UART_OK;
}

hn_uart_result hn_uart_event(hn_uart *u, hn_uart_id id, hn_ticket t, hn_uart_irq irq, uint64_t us)
{
    const hn_uart_result result = check(u, id, t, us);
    if (result != HN_UART_OK) return result;
    if (irq == HN_UART_DMA_DONE && u->phase == HN_UART_TX && u->de &&
        us - u->sent_us >= HN_UART_DMA_US) {
        u->phase = HN_UART_WAIT_TC;
    } else if (irq == HN_UART_TC && u->phase == HN_UART_WAIT_TC && u->de &&
               us - u->sent_us >= HN_UART_TC_US) {
        u->phase = HN_UART_RX;
        u->de = false;
        u->tc_us = us;
    } else {
        return fault(u);
    }
    u->last_us = us;
    return HN_UART_OK;
}

hn_uart_result hn_uart_chunk(hn_uart *u, hn_uart_id id, hn_ticket t, size_t len, uint64_t us)
{
    const hn_uart_result result = check(u, id, t, us);
    if (result != HN_UART_OK) return result;
    // Captures are rounded up to whole microseconds. The elapsed time between
    // two rounded captures can be as short as floor(2.5 us per byte).
    if (u->phase != HN_UART_RX || u->de || !len || u->used >= HN_MOTOR_RX_LEN ||
        len > HN_MOTOR_RX_LEN - (size_t)u->used || us - u->tc_us < 5 * (u->used + len) / 2 ||
        us - u->last_us < 5 * len / 2) return fault(u);
    u->used += (uint8_t)len;
    u->last_us = us;
    return HN_UART_OK;
}
