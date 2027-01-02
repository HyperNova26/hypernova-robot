// SPDX-License-Identifier: Apache-2.0
// Separate Cortex-M4 SIM image. Only the emulator mailbox exists. The
// observer, physical pins, HAL and all device transports are absent.
#include "hn_board.h"
#include "l3_sim_wire.h"

enum { BOOT = 1, FLUSH, INPUTS, ARM, SERVICE, WATCH, CAN_RX, BEGIN, TAKE,
       DMA_DONE, UART_TC, UART_RX, REPORT, BUS_OFF };
typedef struct {
    uint32_t ok, armed, halted, inhibited, stop, confirmed, answered, brake_answered,
             catch_requested, watchdog, local_support, lanes;
    uint8_t data[L3_GROUP];
} sim_output;
typedef struct { uint32_t ready; sim_input input; sim_output output; } mailbox;
_Static_assert(sizeof(sim_input) == 380 && sizeof(sim_output) == 408, "mailbox layout");

static hn_board board;
static hn_identity id;
static hn_ticket tickets[HN_LEGS];
static uint32_t tokens[HN_LEGS], report_seq;
extern volatile mailbox __sim_io;
extern void l3_wait(void);

static bool take(uint32_t now, sim_output *out)
{
    hn_board_watch(&board, now);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        const hn_uart_id port = hn_uart_route(id, leg);
        hn_transmission tx;
        bool sent = board.support.active ? hn_board_support_take(&board, port, now, &tx)
                    : hn_board_take(&board, port, board.runtime.halted, now, &tx);
        if (!sent) continue;
        // Keep the dispatch ticket with its virtual DMA descriptor. An
        // interrupt from a retired transfer cannot claim the live ticket.
        tickets[leg] = tx.ticket;
        uint8_t *p = out->data + 24*leg;
        ++tokens[leg];
        memcpy(p, &tokens[leg], 4);
        p[4] = port;
        p[5] = tx.ticket.slot;
        memcpy(p+6, tx.bytes, HN_MOTOR_TX_LEN);
        out->lanes |= 1u << leg;
    }
    return out->lanes != 0;
}

static bool step(const sim_input *e, sim_output *out)
{
    const uint32_t now = e->now;
    if (e->op == BOOT) {
        if (id.generation || !e->a || !e->b || !e->c) return false;
        id = (hn_identity){HN_L3_SIM, HN_CONFIG_L3_SIM, e->a, e->b, e->c};
        return hn_board_boot(&board, id, now);
    }
    if (!id.generation) return false;
    switch (e->op) {
    case FLUSH:
        for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
            const hn_serial *s = &board.runtime.bus[leg];
            if (s->draining && !s->flushed &&
                !hn_board_flushed(&board, hn_uart_route(id, leg), now)) return false;
        }
        return true;
    case INPUTS:
        // Explicit SIM rail and safety observations, independent of CAN.
        hn_board_power(&board, e->a == 1, now);
        hn_board_safety(&board, e->b == HN_SAFETY_ALL ? HN_SAFETY_ALL : 0, now);
        return hn_board_inputs_valid(&board, board.now_us);
    case ARM: return hn_board_arm(&board, e->a == 1, now);
    case SERVICE: return hn_board_service(&board, now);
    case WATCH: hn_board_watch(&board, now); return !board.runtime.inhibited;
    case CAN_RX: {
        hn_fdcan_packet p = {.dlc = HN_FDCAN_DLC, .fd = true};
        if (!unpack_can(e->data, &p.frame)) {
            hn_board_can_error(&board, HN_FDCAN_FORMAT, now);
            return false;
        }
        hn_fdcan_result r = hn_board_push(&board, &p, e->a, now);
        return r == HN_FDCAN_QUEUED || r == HN_FDCAN_STOP || r == HN_FDCAN_HANDOVER;
    }
    case BEGIN:
        return hn_board_process(&board, now) == HN_OK && hn_board_begin(&board, now);
    case TAKE: return take(now, out);
    case DMA_DONE: case UART_TC: case UART_RX: {
        const unsigned leg = hn_uart_leg(id, e->a);
        if (leg >= HN_LEGS || !e->b || e->b != tokens[leg]) {
            hn_board_watch(&board, now);
            return false;
        }
        if (e->op == UART_RX)
            return hn_board_rx(&board, e->a, tickets[leg], e->c, e->data, HN_MOTOR_RX_LEN,
                               true, false, now) == HN_SERIAL_COMPLETE;
        return hn_board_irq(&board, e->a, tickets[leg],
                            e->op == DMA_DONE ? HN_UART_DMA_DONE : HN_UART_TC, now) == HN_UART_OK;
    }
    case REPORT: {
        hn_frame f[1 + HN_LEGS];
        if (!hn_board_stage(&board, ++report_seq, now) || !hn_board_deliver(&board, f, now))
            return false;
        for (unsigned i = 0; i <= HN_LEGS; ++i) pack_can(out->data + L3_FRAME*i, &f[i]);
        return true;
    }
    case BUS_OFF: hn_board_can_error(&board, HN_FDCAN_BUS_OFF, now); return board.runtime.halted;
    default: hn_board_interlock(&board, true, now); return false;
    }
}

void l3_main(void)
{
    __sim_io.ready = 0;
    __sim_io.output = (sim_output){0};
    for (;;) {
        l3_wait();
        if (__sim_io.ready != 1) continue;
        const sim_input event = __sim_io.input;
        sim_output out = {0};
        out.ok = step(&event, &out);
        const hn_runtime *r = &board.runtime;
        out.armed = r->armed;
        out.halted = r->halted;
        out.inhibited = r->inhibited;
        out.watchdog = r->watchdog;
        out.stop = r->control.stop;
        out.confirmed = r->control.confirmed;
        out.answered = r->control.motion.answered;
        out.brake_answered = r->control.brake.answered;
        out.catch_requested = board.catch_requested;
        out.local_support = board.support.active;
        __sim_io.output = out;
        __sim_io.ready = 0;
    }
}
