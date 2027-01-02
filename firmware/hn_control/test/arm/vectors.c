// SPDX-License-Identifier: Apache-2.0
// Identical memory-only C vectors for native and Cortex-M4 Thumb emulation.
// No operating system, addresses of peripherals, bootloader or board startup.
#include "hn_board.h"
#include "sim_safety.h"

#include <string.h>

uint32_t hn_m28_results[16];

#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)

static void reply_bytes(uint8_t id, uint8_t mode, const uint8_t *position, uint8_t data[HN_MOTOR_RX_LEN])
{
    data[0] = 0xfd;
    data[1] = 0xee;
    data[2] = (mode << 4) | id;
    if (position) memcpy(&data[7], position, 4);
    else data[7] = 1 + id;
    data[11] = 30 + id;
    uint16_t crc = 0;
    for (unsigned i = 0; i < 14; ++i) {
        crc ^= data[i];
        for (unsigned j = 0; j < 8; ++j)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0x8408u : 0u);
    }
    data[14] = (uint8_t)crc;
    data[15] = (uint8_t)(crc >> 8);
}

// Copy the first host hip wave just before the last leg would reply. That
// port now stays silent, while the three healthy ports continue independently.
static int silent_leg(hn_board b, const hn_uart_id port[HN_LEGS], uint32_t start)
{
    const uint32_t trip = start + HN_REPLY_US;
    const hn_control *c = &b.runtime.control;
    hn_board_watch(&b, trip-1);
    CHECK(c->busy && c->motion.answered == 0x49 && !b.catch_requested);
    hn_board_watch(&b, trip);
    hn_partial state = hn_board_partial(&b);
    CHECK(c->stop == HN_NO_REPLY && c->failed_slot == 9 && !b.support.active);
    CHECK(state.catch_requested && state.requested_us == trip && state.affected == (1u << 9));
    CHECK(!state.silent_legs && !state.complete && !state.brake_timeout);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) CHECK(hn_board_flushed(&b, port[leg], trip));

    // Poll twice per timeout. A silent lane requires another quiet interval
    // after its explicit purge, even if the other lanes are already done.
    unsigned missing = 0;
    for (unsigned step = 0; step <= 10; ++step) {
        const uint32_t now = trip + HN_REPLY_US + step * (HN_REPLY_US / 2);
        if (step % 4 == 2) {
            hn_board_watch(&b, now-1);
            state = hn_board_partial(&b);
            CHECK(state.brake_timeout == missing && !state.silent_legs && !state.complete);
            CHECK(hn_board_flushed(&b, port[3], now));
            missing |= 1u << (9 + step/4);
        }
        if (step % 8 == 0) {
            CHECK(hn_board_service(&b, now));
            hn_sim_supply(&b, now);
        }
        hn_transmission tx[HN_LEGS];
        const unsigned ports = step == 0 ? 15 : step <= 2 ? 7 : step % 4 == 0 ? 8 : 0;
        CHECK(hn_board_protect(&b, now, tx) == ports);
        for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
            if (!(ports & (1u << leg))) {
                CHECK(!tx[leg].bus);
                continue;
            }
            CHECK(tx[leg].ticket.slot == 3*leg + (leg == 3 ? step/4 : step));
            CHECK(tx[leg].ticket.mode == HN_MOTOR_BRAKE && !tx[leg].ticket.seq);
            CHECK(hn_board_irq(&b, port[leg], tx[leg].ticket, HN_UART_DMA_DONE, now+40) == HN_UART_OK);
        }
        for (unsigned leg = 0; leg < HN_LEGS; ++leg)
            if (ports & (1u << leg))
                CHECK(hn_board_irq(&b, port[leg], tx[leg].ticket, HN_UART_TC, now+43) == HN_UART_OK);
        for (unsigned leg = 0; leg < 3; ++leg) {
            if (!(ports & (1u << leg))) continue;
            uint8_t rx[HN_MOTOR_RX_LEN] = {0};
            reply_bytes((uint8_t)step, HN_MOTOR_BRAKE, NULL, rx);
            CHECK(hn_board_rx(&b, port[leg], tx[leg].ticket, now+100, rx, sizeof rx, true,
                              false, now+100) == HN_SERIAL_COMPLETE);
        }
        state = hn_board_partial(&b);
        CHECK(state.brake_timeout == missing && !state.motor_errors);
        CHECK(state.silent_legs == (step == 10 ? 8 : 0) && state.complete == (step == 10));
        if (step >= 2) CHECK(state.brake_valid == 0x1ff);
    }
    CHECK(state.affected == 0xe00 && c->brake.sent == HN_ALL_AXES && c->brake_failed == 0xe00);
    CHECK(c->stop == HN_NO_REPLY && c->rx.accepted == 1 && !c->confirmed && !c->rx.bound);
    CHECK(!b.runtime.watchdog && !hn_board_arm(&b, true, (uint32_t)b.now_us));
    return 0;
}

// Branch from the assembled host command before transmitting it. This motor
// fixture mirrors the encoded rotor position and produces an independent
// feedback CRC. The original M28 watchdog and output words stay unchanged.
static int powered_stop(hn_board b, const hn_uart_id port[HN_LEGS], uint32_t start)
{
    const uint32_t trip = start + 350, local = trip + HN_REPLY_US;
    hn_transmission tx[HN_LEGS];
    for (unsigned round = 0; round < 2; ++round) {
        if (round) {
            hn_sim_supply(&b, trip);
            hn_board_can_error(&b, HN_FDCAN_BUS_OFF, trip);
            CHECK(b.support.active && b.runtime.control.stop == HN_IO_FAULT);
            for (unsigned leg = 0; leg < HN_LEGS; ++leg)
                CHECK(hn_board_flushed(&b, port[leg], trip));
            CHECK(!hn_board_support_take(&b, port[0], local-1, tx));
            CHECK(hn_board_service(&b, local));
            CHECK(!hn_board_take(&b, port[0], false, local, tx));
        }
        for (unsigned axis = 0; axis < 3; ++axis) {
            const uint32_t now = (round ? local : start) + 110*axis;
            for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
                CHECK(round ? hn_board_support_take(&b, port[leg], now, &tx[leg]) :
                              hn_board_take(&b, port[leg], false, now, &tx[leg]));
                CHECK(tx[leg].ticket.slot == 3*leg+axis && tx[leg].ticket.seq == round+1);
            }
            for (unsigned leg = 0; leg < HN_LEGS; ++leg)
                CHECK(hn_board_irq(&b, port[leg], tx[leg].ticket, HN_UART_DMA_DONE, now+40) == HN_UART_OK);
            for (unsigned leg = 0; leg < HN_LEGS; ++leg)
                CHECK(hn_board_irq(&b, port[leg], tx[leg].ticket, HN_UART_TC, now+43) == HN_UART_OK);
            for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
                uint8_t rx[HN_MOTOR_RX_LEN] = {0};
                if (!round && !axis && leg == 3) {
                    const int partial = silent_leg(b, port, start);
                    if (partial) return partial;
                }
                reply_bytes((uint8_t)axis, HN_MOTOR_FOC, &tx[leg].bytes[7], rx);
                CHECK(hn_board_rx(&b, port[leg], tx[leg].ticket, now+100, rx, sizeof rx, true,
                                  false, now+100) == HN_SERIAL_COMPLETE);
            }
        }
    }
    CHECK(b.support.completed == 1 && b.support.round.answered == HN_ALL_AXES);
    CHECK(b.runtime.control.confirmed == 1 && !b.runtime.control.rx.bound);
    const uint32_t next = local + HN_SUPPORT_PERIOD_US;
    for (uint32_t t = local + HN_SERVICE_US; t <= next; t += HN_SERVICE_US) {
        hn_sim_supply(&b, t);
        CHECK(hn_board_service(&b, t));
    }
    CHECK(hn_board_support_take(&b, port[0], next, tx) && b.uart[0].de && tx[0].ticket.seq == 3);
    hn_board_power(&b, false, next+1);
    CHECK(!b.support.active && b.support.phase == HN_SUPPORT_INHIBITED && b.runtime.inhibited);
    CHECK(!b.uart[0].de && !b.runtime.bus[0].active && b.runtime.control.stop == HN_IO_FAULT);
    hn_board_power(&b, true, next+2);
    CHECK(!hn_board_support_take(&b, port[0], next+2, tx) && !hn_board_arm(&b, true, next+2));
    return 0;
}

static int scenario(hn_identity id, uint32_t *words)
{
    const uint32_t t = 1000000;
    hn_board b = {0};
    const hn_runtime *r = &b.runtime;
    hn_uart_id port[HN_LEGS];
    CHECK(hn_board_boot(&b, id, t));
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        port[leg] = hn_uart_route(id, leg);
        CHECK(hn_board_flushed(&b, port[leg], t));
    }
    hn_ticket prior = {.identity = id, .seq = 1, .mode = HN_MOTOR_FOC};
    --prior.identity.mcu_boot;
    uint8_t old[HN_MOTOR_RX_LEN] = {0};
    reply_bytes(0, HN_MOTOR_FOC, NULL, old);
    CHECK(hn_board_rx(&b, port[0], prior, t+150, old, sizeof old, true, false, t+150) == HN_SERIAL_STALE);
    CHECK(!hn_board_arm(&b, true, t+399) && !hn_board_arm(&b, false, t+400));
    CHECK(!hn_board_arm(&b, true, t+400));
    hn_board_power(&b, true, t+400);
    CHECK(!hn_board_arm(&b, true, t+400));
    hn_board_safety(&b, HN_SAFETY_ALL, t+400);
    CHECK(hn_board_arm(&b, true, t+400));
    hn_target axes[HN_AXES] = {0};
    for (unsigned i = 0; i < HN_AXES; ++i) {
        const int16_t q[] = {0, 810, -1500};
        axes[i] = (hn_target){q[i%3], 0, 0, 2500, 500};
    }
    hn_message m = {.identity = id, .kind = HN_CMD, .mode = HN_ACTIVE, .seq = 1};
    m.body.cmd.deadline_ms = 1038;
    m.body.cmd.group_crc = hn_group_crc(axes);
    hn_fdcan_packet packet = {.fd = true, .dlc = HN_FDCAN_DLC};
    for (m.part = 0; m.part < HN_LEGS; ++m.part) {
        memcpy(m.body.cmd.axes, &axes[3*m.part], sizeof m.body.cmd.axes);
        CHECK(hn_encode(&m, &packet.frame));
        CHECK(hn_board_push(&b, &packet, t+400, t+400) == HN_FDCAN_QUEUED);
        CHECK(!hn_board_begin(&b, t+400));
    }
    CHECK(b.can.count == HN_LEGS && !r->control.rx.accepted);
    CHECK(hn_board_process(&b, t+400) == HN_OK && hn_board_begin(&b, t+400));
    const int powered = powered_stop(b, port, t+400);
    if (powered) return powered;
    uint32_t digest = 0;
    for (unsigned axis = 0; axis < 3; ++axis) {
        hn_transmission tx[HN_LEGS];
        const uint32_t now = t + 400 + 110*axis;
        uint8_t rx[HN_LEGS][HN_MOTOR_RX_LEN] = {{0}};
        for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
            CHECK(hn_board_take(&b, port[leg], false, now, &tx[leg]));
            CHECK(tx[leg].ticket.slot == 3*leg+axis);
            reply_bytes((uint8_t)axis, HN_MOTOR_FOC, &tx[leg].bytes[7], rx[leg]);
            digest = digest * 31u + hn_crc16(tx[leg].bytes, HN_MOTOR_TX_LEN);
        }
        for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
            CHECK(hn_board_irq(&b, port[leg], tx[leg].ticket, HN_UART_DMA_DONE, now+40) == HN_UART_OK);
            CHECK(b.uart[leg].de && b.uart[leg].phase == HN_UART_WAIT_TC);
        }
        for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
            CHECK(hn_board_irq(&b, port[leg], tx[leg].ticket, HN_UART_TC, now+43) == HN_UART_OK);
            CHECK(!b.uart[leg].de && b.uart[leg].phase == HN_UART_RX);
        }
        for (unsigned leg = 0; leg < HN_LEGS; ++leg)
            CHECK(hn_board_rx(&b, port[leg], tx[leg].ticket, now+70, rx[leg], 8, false, false,
                              now+70) == HN_SERIAL_PARTIAL);
        if (!axis) {
            CHECK(hn_board_rx(&b, port[0], prior, now+90, old, sizeof old, true, false, now+90)
                  == HN_SERIAL_STALE);
            CHECK(!r->control.motion.answered && r->bus[0].used == 8 && b.uart[0].used == 8);
        }
        for (unsigned leg = 0; leg < HN_LEGS; ++leg)
            CHECK(hn_board_rx(&b, port[leg], tx[leg].ticket, now+100, rx[leg]+8, 8, true, false,
                              now+100) == HN_SERIAL_COMPLETE);
    }
    CHECK(r->control.confirmed == 1 && r->control.motion.answered == HN_ALL_AXES);
    CHECK(hn_board_service(&b, t+1000));
    hn_sim_supply(&b, t+1000);
    hn_frame report[1 + HN_LEGS];
    CHECK(hn_board_stage(&b, 1, t+1000) && hn_board_deliver(&b, report, t+1000));
    for (unsigned i = 0; i <= HN_LEGS; ++i) {
        CHECK(hn_decode(&report[i], &m));
        CHECK(i ? m.body.fb.valid == 7 : m.body.status.applied == 1);
        digest = digest * 31u + hn_crc16(report[i].data, 62);
    }

    // A healthy host heartbeat and status requests cannot feed a stalled MCU.
    m = (hn_message){.identity = id, .kind = HN_HOST_HB, .seq = 1};
    CHECK(hn_encode(&m, &packet.frame));
    CHECK(hn_board_push(&b, &packet, t+2999, t+2999) == HN_FDCAN_QUEUED);
    CHECK(hn_board_process(&b, t+2999) == HN_OK && !r->watchdog);
    CHECK(!hn_board_service(&b, t+3000) && r->watchdog && r->tripped_us == t+3000);
    CHECK(!hn_board_arm(&b, true, t+3000) && r->inhibited && !r->control.rx.bound);
    CHECK(hn_board_stage(&b, 2, t+3000) && hn_board_deliver(&b, report, t+3000));
    for (unsigned i = 0; i <= HN_LEGS; ++i) {
        CHECK(hn_decode(&report[i], &m));
        CHECK(i ? !m.body.fb.valid : m.body.status.fault_bits && m.body.status.applied == 1);
    }

    hn_stop_monitor monitor = {0};
    CHECK(hn_stop_begin(&monitor, t, 1, true));
    hn_stop_sample sample = {.valid = true, .in_limits = true, .feet = 15, .axes = HN_ALL_AXES};
    for (unsigned i = 0; i < HN_STOP_SAMPLES; ++i) {
        sample.us = t + i * HN_STOP_STEP_US;
        sample.feet = i == 500 ? 7 : 15;
        hn_stop_observe(&monitor, &sample, sample.us);
    }
    CHECK(monitor.state == HN_STOP_SUPPORTED && monitor.fault_latched);
    CHECK(!hn_stop_restart(&monitor, sample.us, 2, true));
    words[0] = id.config;
    words[1] = digest;
    words[2] = r->control.motion.answered;
    words[3] = r->control.confirmed;
    words[4] = (uint32_t)(r->tripped_us - r->serviced_us);
    words[5] = r->control.stop;
    words[6] = monitor.samples;
    words[7] = (uint32_t)monitor.confirmed_us;
    return 0;
}

int hn_m28_vectors(void)
{
    const int first = scenario((hn_identity){HN_PCBA, HN_CONFIG_PCBA, 11, 22, 1}, hn_m28_results);
    if (first) return first;
    return scenario((hn_identity){HN_R7, HN_CONFIG_R7, 11, 22, 1}, hn_m28_results + 8);
}
