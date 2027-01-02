// SPDX-License-Identifier: Apache-2.0
// M29 SIM. All commands and replies pass through the virtual peripherals.
#include "hn_board.h"
#include "sim_safety.h"
#include "virtual_motor.hpp"

#include <array>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error( \
    std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #x); } while (0)
using Batch = std::array<hn_fdcan_packet, HN_LEGS>;

hn_fdcan_packet packet(const hn_message &m) {
  hn_fdcan_packet p{};
  p.fd = true;
  p.dlc = HN_FDCAN_DLC;
  CHECK(hn_encode(&m, &p.frame));
  return p;
}

Batch command(hn_identity id, uint32_t seq, uint32_t deadline) {
  hn_target axes[HN_AXES]{};
  for (unsigned i = 0; i < HN_AXES; ++i) {
    const int16_t position[] = {0, 810, -1500};
    axes[i] = {position[i % 3], 0, 0, 2500, 500};
  }
  hn_message m{};
  m.identity = id;
  m.kind = HN_CMD;
  m.mode = HN_ACTIVE;
  m.seq = seq;
  m.body.cmd.deadline_ms = deadline;
  m.body.cmd.group_crc = hn_group_crc(axes);
  Batch group{};
  for (m.part = 0; m.part < HN_LEGS; ++m.part) {
    for (unsigned j = 0; j < 3; ++j) m.body.cmd.axes[j] = axes[3*m.part+j];
    group[m.part] = packet(m);
  }
  return group;
}

struct Exchange {
  hn_transmission tx{};
  uint8_t rx[HN_MOTOR_RX_LEN]{};
};

// Wrap the raw timer between capture and processing of a first-round DMA
// chunk. IF-12 deadlines and the local watchdog still use extended time.
constexpr uint64_t boot = UINT32_MAX - 490u;
constexpr uint64_t first = boot + 300, service = boot + 1000, second = service + 100;

void startup(uint8_t board) {
  const hn_identity id{board, board == HN_R7 ? HN_CONFIG_R7 : HN_CONFIG_PCBA, 11, 22, 1};
  hn_board initial{};
  CHECK(hn_board_boot(&initial, id, boot));
  for (unsigned leg = 0; leg < HN_LEGS; ++leg)
    CHECK(hn_board_flushed(&initial, hn_uart_route(id, leg), boot));
  const uint32_t t = boot + 250;
  hn_board_interlock(&initial, false, t);
  CHECK(!hn_board_arm(&initial, true, t) && !initial.runtime.armed);
  CHECK(!hn_board_inputs_valid(&initial, initial.now_us));
  {
    // A pre-arm abort must not grant even a brake sweep when sensors return.
    auto b = initial;
    hn_board_can_error(&b, HN_FDCAN_LOSS, t);
    CHECK(b.runtime.halted && !b.armed_us);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
      CHECK(hn_board_flushed(&b, hn_uart_route(id, leg), t));
    hn_transmission out[HN_LEGS]{};
    CHECK(!hn_board_protect(&b, t + 250, out));
    hn_sim_supply(&b, t + 250);
    CHECK(!hn_board_arm(&b, true, t + 250) && !hn_board_protect(&b, t + 250, out));
    CHECK(!b.runtime.control.brake.sent);
  }
  for (bool power_first : {false, true}) {
    auto b = initial;
    if (power_first) hn_board_power(&b, true, t);
    else hn_board_safety(&b, HN_SAFETY_ALL, t);
    CHECK(!hn_board_arm(&b, true, t));
    CHECK(!hn_board_begin(&b, t) && !b.runtime.armed);
    auto late = b;
    CHECK(hn_board_service(&late, t + HN_SERVICE_US));
    // The second stream and a simultaneous refresh cannot cover a gap in the first.
    hn_sim_supply(&late, t + HN_POWER_FRESH_US);
    CHECK(late.runtime.inhibited && !late.runtime.watchdog);
    CHECK(!hn_board_arm(&late, true, t + HN_POWER_FRESH_US));
    hn_sim_supply(&b, t);
    CHECK(!hn_board_arm(&b, false, t) && hn_board_arm(&b, true, t));
    CHECK(hn_board_service(&b, t + HN_SERVICE_US));
    if (power_first) hn_board_safety(&b, HN_SAFETY_ALL, t + HN_SERVICE_US);
    else hn_board_power(&b, true, t + HN_SERVICE_US);
    hn_board_watch(&b, t + HN_POWER_FRESH_US - 1);
    CHECK(b.runtime.armed && hn_board_inputs_valid(&b, b.now_us));
    hn_sim_supply(&b, t + HN_POWER_FRESH_US);
    CHECK(b.runtime.inhibited && !b.runtime.watchdog && !b.runtime.armed);
    CHECK(b.catch_requested && b.requested_us == boot + 250 + HN_POWER_FRESH_US);
    CHECK(!hn_board_arm(&b, true, t + HN_POWER_FRESH_US));
  }
  for (unsigned mask = 0; mask <= UINT8_MAX; ++mask) {
    if (mask == HN_SAFETY_ALL) continue;
    for (bool armed : {false, true}) {
      auto b = initial;
      hn_board_power(&b, true, t);
      if (armed) {
        hn_board_safety(&b, HN_SAFETY_ALL, t);
        CHECK(hn_board_arm(&b, true, t));
      }
      hn_board_safety(&b, mask, t);
      hn_board_interlock(&b, false, t);
      hn_sim_supply(&b, t);
      CHECK(b.runtime.inhibited && !b.runtime.armed && b.catch_requested == armed);
      CHECK(!hn_board_arm(&b, true, t) && !hn_board_inputs_valid(&b, b.now_us));
    }
  }
}

struct Rig {
  hn_board b{};
  hn_control &c = b.runtime.control;
  hn_identity id;
  m22::VirtualMotor motors[HN_AXES]{};

  hn_uart_id port(unsigned leg) const { return hn_uart_route(id, leg); }

  explicit Rig(uint8_t board, uint32_t epoch = 22)
  : id{board, board == HN_R7 ? HN_CONFIG_R7 : HN_CONFIG_PCBA, 11, epoch, 1} {
    CHECK(hn_board_boot(&b, id, boot));
    CHECK(b.now_us == boot);
    b.bus_off_brake_only = true;  // Original M29 brake-sweep comparison.
    hn_sim_supply(&b, boot);
    for (unsigned i = 0; i < HN_AXES; ++i) motors[i] = m22::standing_motor(i);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      CHECK(!hn_board_arm(&b, true, boot));
      CHECK(hn_board_flushed(&b, port(leg), boot));
    }
    CHECK(!hn_board_arm(&b, true, boot+249) && !hn_board_arm(&b, false, boot+250));
    CHECK(hn_board_arm(&b, true, boot+250));
  }

  void queue(uint32_t seq, uint64_t t) {
    for (const auto &p : command(id, seq, t/1000 + 38))
      CHECK(hn_board_push(&b, &p, t, t) == HN_FDCAN_QUEUED);
    CHECK(b.can.count == HN_LEGS && !c.rx.ready && c.rx.accepted < seq);
  }

  void begin(uint32_t seq, uint64_t t) {
    queue(seq, t);
    CHECK(hn_board_process(&b, t) == HN_OK && !b.can.count);
    CHECK(c.rx.accepted == seq && hn_board_begin(&b, t));
  }

  void report(uint32_t seq, uint64_t t, bool valid) {
    hn_frame frames[1 + HN_LEGS]{};
    CHECK(hn_board_stage(&b, seq, t) && hn_board_deliver(&b, frames, t));
    for (unsigned i = 0; i <= HN_LEGS; ++i) {
      hn_message m{};
      CHECK(hn_decode(&frames[i], &m) && hn_same_identity(m.identity, id) && m.seq == seq);
      if (i == 0) {
        CHECK(m.kind == HN_STATUS && m.body.status.mcu_ms == t/1000);
        CHECK(m.body.status.accepted == c.rx.accepted && m.body.status.applied == c.confirmed);
        CHECK(m.body.status.fault_bits == ((!valid && c.stop != HN_CUT) || c.brake_failed ? 1u : 0u));
      } else {
        CHECK(m.kind == HN_FB && m.part == i-1 && m.body.fb.valid == (valid ? 7 : 0));
        CHECK(m.body.fb.mcu_ms == (valid ? c.motion.started_us : t)/1000);
      }
    }
    CHECK(!hn_board_deliver(&b, frames, t));
  }

  Exchange launch(unsigned slot, uint64_t t, bool brake = false) {
    const unsigned leg = slot / 3;
    Exchange e;
    CHECK(hn_board_take(&b, port(leg), brake, t, &e.tx));
    CHECK(e.tx.ticket.slot == slot && e.tx.ticket.mode == (brake ? HN_MOTOR_BRAKE : HN_MOTOR_FOC));
    CHECK(hn_same_identity(e.tx.ticket.identity, id));
    CHECK(b.uart[leg].phase == HN_UART_TX && b.uart[leg].de);
    return e;
  }

  void transmit(Exchange &e, uint64_t t) {
    const auto slot = e.tx.ticket.slot;
    const unsigned leg = slot / 3;
    CHECK(hn_board_irq(&b, port(leg), e.tx.ticket, HN_UART_DMA_DONE, t+40) == HN_UART_OK);
    CHECK(b.uart[leg].phase == HN_UART_WAIT_TC && b.uart[leg].de);
    CHECK(hn_board_irq(&b, port(leg), e.tx.ticket, HN_UART_TC, t+43) == HN_UART_OK);
    CHECK(b.uart[leg].phase == HN_UART_RX && !b.uart[leg].de);
    CHECK(motors[slot].exchange(e.tx.bytes, sizeof e.tx.bytes, e.rx, sizeof e.rx, 0, t));
  }

  void finish(const Exchange &e, uint64_t t) {
    const auto ticket = e.tx.ticket;
    const unsigned leg = ticket.slot / 3;
    CHECK(hn_board_rx(&b, port(leg), ticket, t+70, e.rx, 8, false, false, t+100) == HN_SERIAL_PARTIAL);
    CHECK(hn_board_rx(&b, port(leg), ticket, t+100, e.rx+8, 8, true, false, t+100) == HN_SERIAL_COMPLETE);
    CHECK(b.uart[leg].phase == HN_UART_IDLE && !b.uart[leg].de);
  }

  // The four legs transmit concurrently. A prior boot can reuse all sequence numbers.
  void wave(unsigned axis, uint64_t t, bool brake = false, const hn_ticket *old = nullptr) {
    Exchange e[HN_LEGS];
    for (unsigned i = 0; i < HN_LEGS; ++i) e[i] = launch(3*i+axis, t, brake);
    if (old) {
      const auto leg = old->slot/3;
      CHECK(hn_board_irq(&b, port(leg), *old, HN_UART_TC, t+20) == HN_UART_STALE);
      CHECK(b.uart[leg].de && b.uart[leg].phase == HN_UART_TX);
    }
    for (unsigned i = 0; i < HN_LEGS; ++i) {
      CHECK(hn_board_irq(&b, port(i), e[i].tx.ticket, HN_UART_DMA_DONE, t+40) == HN_UART_OK);
      CHECK(b.uart[i].de);
    }
    for (unsigned i = 0; i < HN_LEGS; ++i) {
      CHECK(hn_board_irq(&b, port(i), e[i].tx.ticket, HN_UART_TC, t+43) == HN_UART_OK);
      CHECK(!b.uart[i].de);
      CHECK(motors[3*i+axis].exchange(e[i].tx.bytes, HN_MOTOR_TX_LEN, e[i].rx, HN_MOTOR_RX_LEN, 0, t));
    }
    if (old) {
      const auto leg = old->slot/3;
      // The old MCU timer epoch has no relation to the active capture clock.
      CHECK(hn_board_rx(&b, port(leg), *old, 0x40000000u, e[leg].rx, HN_MOTOR_RX_LEN,
                        true, false, t+90) == HN_SERIAL_STALE);
      CHECK(b.uart[leg].phase == HN_UART_RX && !(c.motion.answered & (1u << old->slot)));
    }
    for (const auto &p : e) finish(p, t);
  }

  void prime() {
    begin(1, first);
    for (unsigned i = 0; i < 3; ++i) wave(i, first+110*i);
    CHECK(b.now_us == first+320 && c.confirmed == 1 && c.motion.answered == HN_ALL_AXES);
    report(1, first+320, true);
    CHECK(hn_board_service(&b, uint32_t(service)));
    hn_sim_supply(&b, uint32_t(service));
  }

  Exchange victim(unsigned slot) {
    begin(2, second);
    for (unsigned i = 0; i < slot%3; ++i) wave(i, second+110*i);
    return launch(slot, second+110*(slot%3));
  }

  void blocked(uint32_t confirmed = 1) {
    const uint32_t t = b.now_us;
    const auto cause = c.stop;
    const auto sent = c.motion.sent;
    CHECK(cause != HN_RUN && !c.busy && !c.rx.bound && !c.rx.ready && !b.runtime.armed);
    CHECK(!hn_board_arm(&b, true, t) && !hn_board_begin(&b, t));
    CHECK(!hn_board_boot(&b, id, t));
    hn_identity next = id;
    ++next.generation;
    CHECK(!hn_board_boot(&b, next, t));
    for (unsigned i = 0; i < HN_LEGS; ++i) {
      hn_transmission tx{};
      CHECK(!b.uart[i].de && b.uart[i].phase == HN_UART_IDLE);
      CHECK(!hn_board_take(&b, port(i), false, t, &tx) && !tx.bus);
      if (b.runtime.inhibited) CHECK(!hn_board_take(&b, port(i), true, t, &tx));
    }
    CHECK(c.stop == cause && c.motion.sent == sent && c.confirmed == confirmed);
  }

  void record(std::ostream &out, const std::string &name, unsigned slot) const {
    out << "{\"board\":\"" << (id.board == HN_R7 ? "R7" : "PCBA") << "\",\"case\":\"" << name
        << "\",\"slot\":" << slot << ",\"us\":" << b.now_us << ",\"stop\":" << c.stop
        << ",\"accepted\":" << c.rx.accepted << ",\"confirmed\":" << c.confirmed
        << ",\"sent\":" << c.motion.sent << ",\"answered\":" << c.motion.answered
        << ",\"brake_sent\":" << c.brake.sent << ",\"brake_answered\":" << c.brake.answered
        << ",\"brake_failed\":" << c.brake_failed << ",\"can_fault\":" << b.can.fault
        << ",\"watchdog\":" << b.runtime.watchdog
        << ",\"timer_fault\":" << b.timer_fault << ",\"inhibited\":" << b.runtime.inhibited << "}\n";
  }
};

void safety_in_motion(uint8_t board) {
  for (auto lost : {HN_ESTOP_CLEAR, HN_CONTACTOR_CLOSED, HN_INTERLOCK_CLEAR}) {
    Rig x(board);
    x.prime();
    x.begin(2, second);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) x.launch(3*leg, second);
    hn_board_safety(&x.b, HN_SAFETY_ALL & ~lost, uint32_t(second+1));
    CHECK(x.b.runtime.inhibited && x.c.stop == HN_INTERLOCK);
    CHECK(x.b.catch_requested && x.b.requested_us == second+1);
    hn_sim_supply(&x.b, uint32_t(second+2));
    x.blocked();
  }
}

void axis_trial(uint8_t board, unsigned slot, const std::string &name, std::ostream &out) {
  Rig x(board);
  x.prime();
  if (name == "brake_duplicate") {
    hn_message m{};
    m.identity = x.id;
    m.kind = HN_STOP;
    m.seq = 2;
    const auto p = packet(m);
    CHECK(hn_board_push(&x.b, &p, uint32_t(second), uint32_t(second)) == HN_FDCAN_STOP);
    const auto port = x.port(slot/3);
    CHECK(hn_board_flushed(&x.b, port, uint32_t(second)));
    for (unsigned i = 0; i <= slot%3; ++i) {
      const auto t = second + 250 + i*110;
      auto e = x.launch(3*(slot/3)+i, t, true);
      x.transmit(e, t);
      x.finish(e, t);
      if (i == slot%3) {
        CHECK(hn_board_stage(&x.b, 2, t+100));
        // Invalid timestamp is rejected before the serial parser. Keep
        // both the original acknowledgment and the new diagnostic bit.
        CHECK(hn_board_rx(&x.b, port, e.tx.ticket, t+101, e.rx, sizeof e.rx, true, false, t+100)
              == HN_SERIAL_FAULT);
      }
    }
    CHECK(x.c.stop == HN_CUT && x.c.brake_failed == (1u << slot) && (x.c.brake.answered & (1u << slot)));
    CHECK(!x.b.can.tx_pending);
    x.report(3, x.b.now_us, false);
    x.blocked();
    return x.record(out, name, slot);
  }
  if (name == "old_boot") {
    Rig prior(board, 21);
    prior.prime();
    const auto old = prior.victim(slot).tx.ticket;
    x.begin(2, second);
    for (unsigned i = 0; i < 3; ++i)
      x.wave(i, second+110*i, false, i == slot%3 ? &old : nullptr);
    CHECK(x.c.confirmed == 2 && x.c.motion.answered == HN_ALL_AXES && x.c.stop == HN_RUN);
    x.report(2, second+320, true);
    return x.record(out, name, slot);
  }

  auto e = x.victim(slot);
  auto &b = x.b;
  const auto t = second + 110*(slot%3);
  const auto port = x.port(slot/3);
  const auto ticket = e.tx.ticket;
  if (name == "wrong_port") {
    const unsigned other = (slot/3+1)%HN_LEGS;
    x.launch(3*other+slot%3, t);
    CHECK(hn_board_irq(&b, x.port(other), ticket, HN_UART_DMA_DONE, t+40) == HN_UART_FAULT);
  } else if (name == "tx_error") {
    CHECK(hn_board_irq(&b, port, ticket, HN_UART_ERROR, t+1) == HN_UART_FAULT);
  } else if (name == "missing_tc" || name == "early_tc") {
    CHECK(hn_board_irq(&b, port, ticket, HN_UART_DMA_DONE, t+40) == HN_UART_OK);
    if (name == "early_tc") {
      CHECK(hn_board_irq(&b, port, ticket, HN_UART_TC, t+42) == HN_UART_FAULT);
    } else {
      hn_board_watch(&b, t+249);
      CHECK(x.c.busy && b.uart[slot/3].de);
      hn_board_watch(&b, t+250);
      CHECK(x.c.stop == HN_NO_REPLY);
    }
  } else if (name == "interlock") {
    hn_board_interlock(&b, true, t+1);
    hn_board_interlock(&b, false, t+2);
    CHECK(b.runtime.inhibited && x.c.stop == HN_INTERLOCK && !hn_board_inputs_valid(&b, b.now_us));
  } else if (name == "bus_off") {
    for (unsigned i = 0; i < HN_LEGS; ++i)
      if (i != slot/3) x.launch(3*i+slot%3, t);
    hn_board_can_error(&b, HN_FDCAN_BUS_OFF, t+1);
    CHECK(b.can.fault == HN_FDCAN_BUS_OFF && !hn_board_stage(&b, 2, t+2));
  } else {
    x.transmit(e, t);
    if (name == "crc") e.rx[7] ^= 1;
    CHECK(hn_board_rx(&b, port, ticket, t+100, e.rx, name == "short" ? 15 : 16, true,
                      name == "rx_error", t+(name == "late" ? 250 : 100)) != HN_SERIAL_COMPLETE);
    if (name == "crc") CHECK(x.c.stop == HN_BAD_REPLY && x.c.detail == HN_MOTOR_CRC);
    if (name == "late") CHECK(x.c.stop == HN_LATE_REPLY);
  }
  if (name == "wrong_port" || name == "tx_error" || name == "early_tc" ||
      name == "rx_error" || name == "short" || name == "bus_off")
    CHECK(x.c.stop == HN_IO_FAULT);
  const unsigned failed = name == "bus_off" || name == "interlock" ? unsigned(HN_NO_AXIS) :
                          name == "wrong_port" ? (slot+3)%HN_AXES : slot;
  CHECK(x.c.failed_slot == failed);
  CHECK(x.c.rx.accepted == 2 && x.c.last_seq[slot] == 1);
  CHECK(!(x.c.motion.answered & (1u << slot)) && x.c.stop != HN_RUN);
  x.blocked();
  if (name == "bus_off") {
    // An isolated CAN fault may still leave the local brake path usable.
    const uint64_t now = b.now_us;
    hn_transmission tx{};
    CHECK(!hn_board_take(&b, port, true, now, &tx));
    for (unsigned i = 0; i < HN_LEGS; ++i) CHECK(hn_board_flushed(&b, x.port(i), now));
    CHECK(!hn_board_take(&b, port, true, now+249, &tx));
    for (unsigned i = 0; i < 3; ++i) x.wave(i, now+250+110*i, true);
    CHECK(x.c.brake.answered == HN_ALL_AXES && !x.c.brake_failed);
    x.blocked();
  } else x.report(2, b.now_us, false);
  x.record(out, name, slot);
}

void system_trial(uint8_t board, const std::string &name, std::ostream &out) {
  Rig x(board);
  auto &b = x.b;
  if (name == "long_ttl" || name == "max_ttl") {
    const bool over = name == "long_ttl";
    const auto group = command(x.id, 1, first/1000 + HN_MAX_TTL_MS + unsigned(over));
    const auto later = uint32_t(first+1000);
    if (over) {
      CHECK(hn_board_push(&b, group.data(), first, later) == HN_FDCAN_FAULT);
      CHECK(!x.c.rx.accepted && !b.can.count && x.c.stop == HN_IO_FAULT);
      x.blocked(0);
    } else {
      for (const auto &p : group) CHECK(hn_board_push(&b, &p, first, later) == HN_FDCAN_QUEUED);
      CHECK(hn_board_process(&b, later) == HN_OK && hn_board_begin(&b, later));
      CHECK(x.c.rx.active_until == first/1000 + HN_MAX_TTL_MS);
    }
    return x.record(out, name, HN_NO_AXIS);
  }
  if (name == "prearm" || name == "wrap_expiry") {
    const auto group = command(x.id, 1, first/1000+1);
    if (name == "prearm") {
      CHECK(hn_board_push(&b, group.data(), boot+249, first) == HN_FDCAN_FAULT);
      CHECK(b.can.fault == HN_FDCAN_CLOCK);
    } else {
      for (const auto &p : group) CHECK(hn_board_push(&b, &p, first, first) == HN_FDCAN_QUEUED);
      CHECK(hn_board_process(&b, uint32_t(first+1000)) == HN_DEADLINE);
      CHECK(b.now_us == first+1000 && !b.timer_fault);
    }
    CHECK(!x.c.rx.accepted && !x.c.motion.sent && !b.can.count);
    x.blocked(0);
    return x.record(out, name, HN_NO_AXIS);
  }
  x.prime();
  const uint32_t t = uint32_t(second);
  CHECK(hn_board_stage(&b, 2, t) && b.can.tx_pending);
  if (name == "overlap" || name == "pending" || name == "delayed") {
    if (name == "overlap") x.victim(0);
    if (name == "pending") {
      x.queue(2, second);
      CHECK(hn_board_process(&b, t) == HN_OK && x.c.rx.ready);
    }
    const bool delayed = name == "delayed";
    const auto group = command(x.id, delayed ? 2 : 3, second/1000 + 38);
    CHECK(hn_board_push(&b, group.data(), delayed ? uint32_t(first+319) : t, t) == HN_FDCAN_FAULT);
    CHECK(x.c.stop == HN_IO_FAULT && !b.can.count);
  } else if (name == "invalid_port" || name == "misrouted") {
    auto e = x.victim(0);
    if (name == "invalid_port") {
      --e.tx.ticket.identity.mcu_boot;
      CHECK(hn_board_rx(&b, HN_UART_NONE, e.tx.ticket, t, e.rx, sizeof e.rx, true, false, t)
            == HN_SERIAL_FAULT);
    } else {
      CHECK(hn_board_irq(&b, x.port(1), e.tx.ticket, HN_UART_DMA_DONE, t+40) == HN_UART_FAULT);
    }
    CHECK(x.c.stop == HN_IO_FAULT);
  } else if (name == "watchdog") {
    hn_board_watch(&b, uint32_t(service+HN_WATCHDOG_US-1));
    CHECK(!b.runtime.watchdog);
    CHECK(!hn_board_service(&b, uint32_t(service+HN_WATCHDOG_US)));
    CHECK(b.runtime.watchdog && b.runtime.tripped_us == service+HN_WATCHDOG_US);
  } else if (name == "reverse" || name == "ambiguous") {
    hn_board_watch(&b, name == "reverse" ? t-1 : t+0x80000000u);
    CHECK(b.timer_fault && b.runtime.inhibited);
  } else if (name == "expired") {
    for (const auto &p : command(x.id, 2, second/1000 + 1))
      CHECK(hn_board_push(&b, &p, t, t) == HN_FDCAN_QUEUED);
    CHECK(hn_board_process(&b, t+1000) != HN_OK);
  } else if (name == "bad_dlc") {
    auto p = command(x.id, 2, second/1000+38)[0];
    p.dlc = 14;
    CHECK(hn_board_push(&b, &p, t, t) == HN_FDCAN_FAULT && b.can.fault == HN_FDCAN_FORMAT);
  } else {
    hn_message m{};
    m.identity = x.id;
    if (name == "stop_inflight") {
      x.victim(0);
      m.kind = HN_HOST_HB;
      for (m.seq = 1; m.seq <= HN_FDCAN_DEPTH; ++m.seq) {
        const auto heartbeat = packet(m);
        CHECK(hn_board_push(&b, &heartbeat, t, t) == HN_FDCAN_QUEUED);
      }
    } else x.queue(2, second);
    CHECK(b.can.count == HN_FDCAN_DEPTH);
    if (name == "stop_full") CHECK(b.can.tx_pending);
    m.seq = 7;
    m.kind = name == "overflow" ? HN_HOST_HB : HN_STOP;
    const auto p = packet(m);
    const auto result = hn_board_push(&b, &p, t, t);
    if (name == "overflow") {
      CHECK(result == HN_FDCAN_FAULT && b.can.fault == HN_FDCAN_OVERFLOW);
    } else {
      CHECK(result == HN_FDCAN_STOP && x.c.stop == HN_CUT && !b.can.count);
    }
  }
  const bool accepted = name == "stop_inflight" || name == "overlap" || name == "pending" ||
                        name == "invalid_port" || name == "misrouted";
  CHECK(x.c.rx.accepted == (accepted ? 2u : 1u));
  CHECK(!b.can.tx_pending);
  hn_frame tx[1 + HN_LEGS]{};
  CHECK(!hn_board_deliver(&b, tx, b.now_us));
  x.blocked();
  x.record(out, name, HN_NO_AXIS);
}
}  // namespace

int main(int argc, char **argv) {
  try {
    CHECK(argc == 2);
    std::ofstream out(argv[1]);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    unsigned axes = 0, gates = 0;
    for (uint8_t board : {HN_PCBA, HN_R7}) {
      startup(board);
      safety_in_motion(board);
      for (unsigned i = 0; i < HN_AXES; ++i)
        for (const auto &name : {"old_boot", "wrong_port", "tx_error", "early_tc", "missing_tc",
                                 "rx_error", "short", "late", "crc", "interlock", "bus_off", "brake_duplicate"}) {
          axis_trial(board, i, name, out);
          ++axes;
        }
      for (const auto &name : {"prearm", "wrap_expiry", "watchdog", "reverse", "ambiguous", "expired", "bad_dlc",
                               "overflow", "stop_full", "stop_inflight", "overlap", "pending", "delayed",
                               "invalid_port", "misrouted", "long_ttl", "max_ttl"}) {
        system_trial(board, name, out);
        ++gates;
      }
    }
    out.close();
    std::cout << "M45 startup and independent input expiry passed on PCBA and R7\n";
    std::cout << "M29 board SIM passed: " << axes << " axis and " << gates << " system trials\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
