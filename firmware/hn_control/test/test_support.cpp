// SPDX-License-Identifier: Apache-2.0
// SIM. Local stop acknowledgments never complete an interrupted host goal.
#include "hn_board.h"
#include "sim_safety.h"
#include "virtual_motor.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error( \
    std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #x); } while (0)

constexpr uint32_t boot = 1000000, first = boot + 1000, second = first + 20000;
constexpr uint32_t trip = second + 60, local = trip + HN_REPLY_US;
constexpr int16_t pose[] = {0, 810, -1500};

struct Exchange {
  hn_transmission tx{};
  uint8_t rx[HN_MOTOR_RX_LEN]{};
};
using Wave = std::array<Exchange, HN_LEGS>;

struct Rig {
  hn_board b{};
  hn_control &c = b.runtime.control;
  hn_identity id;
  m22::VirtualMotor motor[HN_AXES]{};

  hn_uart_id port(unsigned leg) const { return hn_uart_route(id, leg); }

  explicit Rig(uint8_t board, uint32_t mcu_boot = 22)
  : id{board, board == HN_R7 ? HN_CONFIG_R7 : HN_CONFIG_PCBA, 11, mcu_boot, 1} {
    CHECK(hn_board_boot(&b, id, boot));
    for (unsigned i = 0; i < HN_AXES; ++i) {
      const auto *a = hn_lookup_axis(id.board, id.config, i);
      motor[i].id = a->motor_id;
      motor[i].q = (a->zero_mrad + a->direction * 6.33 * pose[i%3]) / 1000.;
    }
    flush();
    hn_sim_supply(&b, boot+250);
    CHECK(hn_board_arm(&b, true, boot+250));
  }

  void flush() {
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
      CHECK(hn_board_flushed(&b, port(leg), b.now_us));
  }

  void service(uint32_t until, uint32_t last_power = UINT32_MAX) {
    for (uint32_t t = b.runtime.serviced_us + HN_SERVICE_US; t <= until; t += HN_SERVICE_US) {
      CHECK(hn_board_service(&b, t));
      if (t <= last_power) hn_board_power(&b, true, t);
      hn_board_safety(&b, HN_SAFETY_ALL, t);
    }
  }

  void command(uint32_t seq, uint32_t now) {
    hn_target targets[HN_AXES]{};
    for (unsigned i = 0; i < HN_AXES; ++i) targets[i] = {pose[i%3], 0, 0, 2500, 500};
    hn_message m{};
    m.identity = id;
    m.kind = HN_CMD;
    m.mode = HN_ACTIVE;
    m.seq = seq;
    m.body.cmd.deadline_ms = now/1000 + 38;
    m.body.cmd.group_crc = hn_group_crc(targets);
    hn_fdcan_packet p{};
    p.fd = true;
    p.dlc = HN_FDCAN_DLC;
    for (m.part = 0; m.part < HN_LEGS; ++m.part) {
      for (unsigned j = 0; j < 3; ++j) m.body.cmd.axes[j] = targets[3*m.part+j];
      CHECK(hn_encode(&m, &p.frame) && hn_board_push(&b, &p, now, now) == HN_FDCAN_QUEUED);
    }
    CHECK(hn_board_process(&b, now) == HN_OK && hn_board_begin(&b, now));
  }

  Wave start(unsigned axis, uint32_t now, bool support) {
    Wave wave{};
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      auto &tx = wave[leg].tx;
      CHECK(support ? hn_board_support_take(&b, port(leg), now, &tx) :
                      hn_board_take(&b, port(leg), false, now, &tx));
      CHECK(tx.ticket.slot == 3*leg+axis && tx.ticket.mode == HN_MOTOR_FOC);
      CHECK(hn_same_identity(tx.ticket.identity, id) && b.uart[leg].de);
      if (support) CHECK(tx.ticket.seq > c.rx.highest_seq && tx.ticket.seq == b.support.round.seq);
    }
    return wave;
  }

  void transmit(Wave &wave, uint32_t now) {
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
      CHECK(hn_board_irq(&b, port(leg), wave[leg].tx.ticket, HN_UART_DMA_DONE, now+40) == HN_UART_OK);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      auto &e = wave[leg];
      CHECK(hn_board_irq(&b, port(leg), e.tx.ticket, HN_UART_TC, now+43) == HN_UART_OK);
      auto &m = motor[e.tx.ticket.slot];
      CHECK(m.exchange(e.tx.bytes, sizeof e.tx.bytes, e.rx, sizeof e.rx));
      CHECK(m.last.mode == HN_MOTOR_FOC && !m.last.dq && !m.last.tau);
    }
  }

  hn_serial_result receive(const Exchange &e, uint32_t now) {
    return hn_board_rx(&b, port(e.tx.ticket.slot/3), e.tx.ticket, now, e.rx, sizeof e.rx, true, false, now);
  }

  void complete(unsigned axis, uint32_t now, bool support) {
    auto wave = start(axis, now, support);
    transmit(wave, now);
    for (const auto &e : wave) CHECK(receive(e, now+100) == HN_SERIAL_COMPLETE);
  }

  void prime(bool invalid = false) {
    service(first);
    command(1, first);
    if (invalid) motor[0].q = 5.;  // Valid CRC, measured hip beyond its command envelope.
    for (unsigned axis = 0; axis < 3; ++axis) complete(axis, first+110*axis, false);
    CHECK(c.confirmed == 1 && c.motion.answered == HN_ALL_AXES);
  }

  Wave interrupt() {
    service(second);
    command(2, second);
    auto wave = start(0, second, false);
    transmit(wave, second);
    hn_board_can_error(&b, HN_FDCAN_BUS_OFF, trip);
    CHECK(b.support.active && c.stop == HN_IO_FAULT && c.confirmed == 1 && c.rx.accepted == 2);
    CHECK(!b.catch_requested);
    CHECK(!c.motion.answered && c.motion.sent == 0x249 && !b.runtime.armed && !c.rx.bound);
    flush();
    hn_transmission tx{};
    CHECK(!hn_board_support_take(&b, port(0), local-1, &tx) && !tx.bus);
    CHECK(!hn_board_take(&b, port(0), false, local, &tx) && !tx.bus);
    CHECK(!hn_board_take(&b, port(0), true, local, &tx) && !tx.bus);
    return wave;
  }

  void locked() {
    const auto t = b.now_us;
    const auto reason = c.stop;
    CHECK(reason != HN_RUN && b.runtime.halted && !b.runtime.armed && !b.support.active);
    CHECK(!hn_board_arm(&b, true, t) && !hn_board_begin(&b, t));
    hn_board_power(&b, true, t);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      CHECK(!b.uart[leg].de && b.uart[leg].phase == HN_UART_IDLE);
      hn_transmission tx{};
      CHECK(!hn_board_support_take(&b, port(leg), t, &tx) && !tx.bus);
      CHECK(!hn_board_take(&b, port(leg), false, t, &tx) && !tx.bus);
      if (b.runtime.inhibited) CHECK(!hn_board_take(&b, port(leg), true, t, &tx) && !tx.bus);
    }
    CHECK(c.stop == reason && !b.support.active && !c.rx.bound);
  }

  void soft_abort() {
    locked();
    CHECK(!b.runtime.inhibited && c.confirmed == 1 && c.rx.accepted == 2);
    const auto t = b.now_us;
    flush();
    hn_transmission tx{};
    CHECK(!hn_board_take(&b, port(0), true, t+249, &tx));
    CHECK(hn_board_take(&b, port(0), true, t+250, &tx) && tx.ticket.mode == HN_MOTOR_BRAKE);
    CHECK(c.brake.sent == 1 && !b.support.active);
  }

  void record(std::ostream &out, const std::string &name, unsigned slot = HN_NO_AXIS) const {
    out << "{\"board\":\"" << (id.board == HN_R7 ? "R7" : "PCBA") << "\",\"case\":\"" << name
        << "\",\"slot\":" << slot << ",\"stop\":" << c.stop << ",\"us\":" << b.now_us
        << ",\"accepted\":" << c.rx.accepted << ",\"confirmed\":" << c.confirmed
        << ",\"phase\":" << b.support.phase << ",\"completed\":" << b.support.completed
        << ",\"local_detail\":" << b.support.detail << ",\"local_slot\":" << +b.support.failed_slot
        << ",\"timeout_mask\":" << b.support.timeout_mask << ",\"motor_fault\":" << b.support.motor_fault
        << ",\"support\":" << b.support.active << ",\"local_sent\":" << b.support.round.sent
        << ",\"local_answered\":" << b.support.round.answered << ",\"brake_sent\":" << c.brake.sent
        << ",\"inhibited\":" << b.runtime.inhibited << ",\"watchdog\":" << b.runtime.watchdog << "}\n";
  }
};

void rail_monitor(uint8_t board) {
  constexpr uint32_t sample = second - HN_POWER_FRESH_US;
  {
    Rig x(board);
    x.prime();
    x.service(second, 0);
    CHECK(x.b.runtime.inhibited && x.c.stop == HN_INTERLOCK && !x.c.busy);
    CHECK(x.b.catch_requested && x.b.requested_us == first + HN_POWER_FRESH_US);
    x.locked();
  }
  for (uint32_t arrival : {second-1, second, second+1}) {
    Rig x(board);
    auto &b = x.b;
    x.prime();
    x.service(second-HN_SERVICE_US, sample);
    hn_board_watch(&b, second-1);
    CHECK(b.power_monitored && b.power_us == sample && b.runtime.armed);
    hn_board_power(&b, true, arrival);
    if (arrival < second) {
      CHECK(b.power_us == arrival && !b.runtime.inhibited);
      x.command(2, second);
      x.start(0, second, false);
      hn_board_power(&b, false, second+1);
      CHECK(!b.power_good && b.power_monitored);
    }
    CHECK(b.runtime.inhibited && !b.runtime.watchdog && x.c.stop == HN_INTERLOCK);
    hn_board_interlock(&b, false, second+2);
    x.locked();
    CHECK(b.runtime.inhibited && b.power_us == (arrival < second ? arrival : sample));
  }
  {
    // The last valid motor reply races the rail deadline, without a poll.
    Rig x(board);
    x.prime();
    x.service(second-HN_SERVICE_US, sample);
    x.command(2, second-320);
    x.complete(0, second-320, false);
    x.complete(1, second-210, false);
    auto wave = x.start(2, second-100, false);
    x.transmit(wave, second-100);
    for (unsigned i = 0; i < HN_LEGS-1; ++i)
      CHECK(x.receive(wave[i], second-1) == HN_SERIAL_COMPLETE);
    CHECK(x.receive(wave.back(), second) == HN_SERIAL_FAULT);
    CHECK(x.b.runtime.inhibited && !x.b.runtime.watchdog && x.c.stop == HN_INTERLOCK);
    CHECK(x.c.confirmed == 1 && x.c.rx.accepted == 2 && x.c.motion.answered != HN_ALL_AXES);
    x.locked();
  }
  {
    // A prior stop retains its cause, but a live brake must be cancelled.
    Rig x(board);
    auto &b = x.b;
    x.prime();
    x.service(second-HN_SERVICE_US, sample);
    hn_board_can_error(&b, HN_FDCAN_LOSS, second-500);
    x.flush();
    hn_transmission tx{};
    CHECK(hn_board_take(&b, x.port(0), true, second-1, &tx));
    hn_transmission out[HN_LEGS]{};
    CHECK(!hn_board_protect(&b, second, out));
    CHECK(b.runtime.inhibited && !b.runtime.watchdog && x.c.stop == HN_IO_FAULT);
    CHECK(x.c.brake_cancelled == 1 && !x.c.brake_failed);
    x.locked();
  }
}

hn_fdcan_packet control_packet(hn_identity id, uint8_t kind, uint32_t seq) {
  hn_message m{};
  m.identity = id;
  m.kind = kind;
  m.seq = seq;
  hn_fdcan_packet packet{{}, HN_FDCAN_DLC, true, false, false};
  CHECK(hn_encode(&m, &packet.frame));
  return packet;
}

void handover(uint8_t board, const std::string &name) {
  Rig x(board);
  auto &b = x.b;
  x.prime(name == "range");
  const uint32_t t = second + (name == "stale" ? 3000 : 0);
  x.service(t, name == "old_power" ? t-HN_POWER_FRESH_US : t);
  auto id = x.id;
  if (name == "boot") ++id.host_boot;
  if (name == "mcu_boot") ++id.mcu_boot;
  if (name == "generation") ++id.generation;
  if (name == "busy") x.command(2, t);
  auto packet = control_packet(x.id, HN_HOST_HB, 2);
  if (name == "fifo")
    for (unsigned n = 0; n < HN_FDCAN_DEPTH; ++n)
      CHECK(hn_board_push(&b, &packet, t, t) == HN_FDCAN_QUEUED);
  const auto request = control_packet(id, HN_HANDOVER, name == "seq" ? 2 : 1);
  // Arrival during a pending round must not become eligible at a later callback.
  const uint32_t captured = name == "early" ? first+319 : t;
  const bool ok = hn_board_push(&b, &request, captured, t) == HN_FDCAN_HANDOVER;
  CHECK(ok == (name == "cut" || name == "can" || name == "interlock"));
  CHECK(b.runtime.halted && !b.runtime.armed &&
        x.c.stop == (name == "old_power" ? HN_INTERLOCK : HN_HOST_STOP) &&
        !x.c.rx.bound && !b.can.count && x.c.confirmed == 1);
  const auto retry = control_packet(x.id, HN_HANDOVER, 1);
  CHECK(hn_board_push(&b, &retry, t, t) != HN_FDCAN_HANDOVER && !hn_board_arm(&b, true, t));
  if (ok) {
    CHECK(hn_board_push(&b, &packet, t, t) == HN_FDCAN_FILTERED && !b.can.count);
    x.flush();
    x.start(0, t+250, true);
    if (name == "cut") {
      packet = control_packet(x.id, HN_STOP, 2);
      CHECK(hn_board_push(&b, &packet, t+251, t+251) == HN_FDCAN_STOP);
    } else if (name == "can") {
      hn_board_can_error(&b, HN_FDCAN_BUS_OFF, t+251);
    } else {
      hn_board_interlock(&b, true, t+251);
    }
  }
  CHECK(b.catch_requested && b.requested_us == t + (ok ? 251 : 0));
  CHECK(b.runtime.inhibited == (name == "old_power" || name == "interlock"));
  x.locked();
}

void handover_transport(uint8_t board) {
  {
    // A buffered frame from the old MCU boot is still invalid when the new
    // controller has independently confirmed the same numerical group.
    Rig previous(board);
    previous.prime();
    const auto buffered = control_packet(previous.id, HN_HANDOVER, previous.c.confirmed);
    Rig rebooted(board, previous.id.mcu_boot + 1);
    rebooted.prime();
    rebooted.service(second);
    CHECK(hn_board_push(&rebooted.b, &buffered, second, second) == HN_FDCAN_FAULT);
    CHECK(rebooted.c.stop == HN_HOST_STOP && rebooted.b.catch_requested);
    rebooted.locked();
  }
  // No other wire field may request a posture, change a deadline, or carry targets.
  for (auto offset : {1, 25, 26, 61, 62}) {
    Rig x(board);
    x.prime();
    x.service(second);
    auto p = control_packet(x.id, HN_HANDOVER, 1);
    CHECK(p.frame.id == 0x081 && p.frame.data[1] == 0x13);
    p.frame.data[offset] ^= 1;
    if (offset != 62) {
      uint8_t bytes[HN_LEN] = {0x81, 0};
      std::copy_n(p.frame.data, HN_LEN-2, bytes+2);
      const auto crc = hn_crc16(bytes, HN_LEN);
      p.frame.data[62] = uint8_t(crc);
      p.frame.data[63] = uint8_t(crc >> 8);
    }
    CHECK(hn_board_push(&x.b, &p, second, second) == HN_FDCAN_FAULT);
    CHECK(x.b.can.fault == HN_FDCAN_FORMAT && x.c.stop == HN_IO_FAULT && x.b.catch_requested);
    x.locked();
  }
  {
    // With no handover delivered, the last grant expires on the MCU's clock.
    Rig x(board);
    x.prime();
    const uint32_t expiry = x.c.rx.active_until * 1000;
    const auto lost = control_packet(x.id, HN_HANDOVER, 1);
    x.service(expiry-1);
    hn_board_watch(&x.b, expiry-1);
    CHECK(x.b.runtime.armed && x.c.rx.active && !x.b.support.active);
    hn_board_watch(&x.b, expiry);
    CHECK(x.c.stop == HN_LINK_FAULT && x.c.confirmed == 1);
    CHECK(x.b.catch_requested && x.b.requested_us == expiry);
    CHECK(hn_board_push(&x.b, &lost, second, expiry) == HN_FDCAN_FAULT);
    x.locked();
  }
  {
    // Accept a small transport delay, but a replay must not buy a second dispatch window.
    Rig x(board);
    x.prime();
    const auto p = control_packet(x.id, HN_HANDOVER, 1);
    const uint32_t t = second + 100;
    x.service(t);
    CHECK(hn_board_push(&x.b, &p, second, t) == HN_FDCAN_HANDOVER);
    CHECK(hn_board_push(&x.b, &p, t+100, t+100) == HN_FDCAN_FILTERED);
    CHECK(x.b.support.first_us == t && x.b.support.active && !x.b.runtime.armed && !x.b.catch_requested);
    x.service(t+HN_GROUP_US);
    hn_board_watch(&x.b, t+HN_GROUP_US);
    CHECK(!x.b.support.active && x.b.catch_requested && x.b.requested_us == t+HN_GROUP_US);
    CHECK(hn_board_push(&x.b, &p, t+HN_GROUP_US, t+HN_GROUP_US) == HN_FDCAN_FAULT);
    x.locked();
  }
  {
    Rig x(board);
    x.prime();
    x.service(second);
    const auto cut = control_packet(x.id, HN_STOP, 2);
    const auto p = control_packet(x.id, HN_HANDOVER, 1);
    CHECK(hn_board_push(&x.b, &cut, second, second) == HN_FDCAN_STOP);
    CHECK(hn_board_push(&x.b, &p, second, second) == HN_FDCAN_FAULT);
    CHECK(x.c.stop == HN_CUT && !x.b.support.completed);
    x.locked();
  }
}

void axis_trial(uint8_t board, unsigned slot, const std::string &name, std::ostream &out) {
  Rig x(board);
  x.prime();
  x.interrupt();
  for (unsigned i = 0; i < slot%3; ++i) x.complete(i, local+110*i, true);
  const uint32_t t = local + 110*(slot%3);
  auto wave = x.start(slot%3, t, true);
  x.transmit(wave, t);
  for (unsigned leg = 0; leg < HN_LEGS; ++leg)
    if (leg != slot/3) CHECK(x.receive(wave[leg], t+100) == HN_SERIAL_COMPLETE);
  auto &e = wave[slot/3];
  if (name == "crc" || name == "motor_error") {
    if (name == "crc") e.rx[7] ^= 1;
    else {
      e.rx[12] = 1;
      m22::seal_feedback(e.rx);
    }
    CHECK(x.receive(e, t+100) == HN_SERIAL_FAULT);
  } else {
    hn_board_watch(&x.b, t+249);
    CHECK(x.b.support.active);
    hn_board_watch(&x.b, t+250);
  }
  CHECK(!x.b.support.active && !(x.b.support.round.answered & (1u << slot)));
  if (name == "timeout") CHECK(x.b.support.timeout_mask == (1u << slot));
  else {
    CHECK(x.b.support.failed_slot == slot && !x.b.support.timeout_mask);
    CHECK(x.b.support.detail == (name == "crc" ? HN_MOTOR_CRC : HN_MOTOR_FAULT));
    CHECK(x.b.support.motor_fault == (name == "motor_error" ? 1u : 0u));
  }
  x.soft_abort();
  x.record(out, name, slot);
}

void implausible_measurement(uint8_t board, unsigned slot, unsigned field, bool initial) {
  Rig x(board);
  auto &b = x.b;
  if (!initial) x.prime();
  const auto start = initial ? first : second;
  x.service(start);
  x.command(initial ? 1 : 2, start);
  for (unsigned i = 0; i < slot%3; ++i) x.complete(i, start + 110*i, false);
  const auto t = start + 110*(slot%3);
  auto wave = x.start(slot%3, t, false);
  if (field == 0) x.motor[slot].q = initial ? 24. : 48.;
  x.transmit(wave, t);
  auto &e = wave[slot/3];
  if (field) {
    const unsigned offset = field == 1 ? 5 : 3;
    const uint16_t raw = field == 1 ? 8000 : 1000;  // 31 rad/s or 24.7 Nm joint-side.
    e.rx[offset] = uint8_t(raw);
    e.rx[offset+1] = uint8_t(raw >> 8);
    m22::seal_feedback(e.rx);
  }
  const auto trip_us = t+100;
  CHECK(x.receive(e, trip_us) == HN_SERIAL_FAULT);
  CHECK(x.c.stop == HN_BAD_REPLY && x.c.detail == HN_MOTOR_RANGE && x.c.failed_slot == slot);
  CHECK(!x.c.motor_fault && !x.c.motor_errors && !(x.c.motion.answered & (1u << slot)));
  CHECK(x.c.confirmed == (initial ? 0u : 1u) && x.c.rx.accepted == x.c.confirmed+1);
  CHECK(b.catch_requested && b.requested_us == trip_us && !b.runtime.inhibited);
  x.locked();
  hn_frame report[1+HN_LEGS]{};
  CHECK(hn_board_stage(&b, 1, trip_us) && hn_board_deliver(&b, report, trip_us));
  for (unsigned i = 0; i <= HN_LEGS; ++i) {
    hn_message m{};
    CHECK(hn_decode(&report[i], &m));
    CHECK(i ? !m.body.fb.valid : (m.body.status.fault_bits && m.body.status.applied == x.c.confirmed));
  }
  x.flush();
  hn_transmission tx[HN_LEGS]{};
  CHECK(hn_board_protect(&b, trip_us+HN_REPLY_US, tx) == 15);
  for (const auto &p : tx) CHECK(p.ticket.mode == HN_MOTOR_BRAKE);
  hn_board_power(&b, false, trip_us+HN_REPLY_US+1);
  CHECK(b.runtime.inhibited && b.requested_us == trip_us && x.c.stop == HN_BAD_REPLY);
  x.locked();
}

// FL hip, synthetic positive direction and 1 mrad rotor zero. Recompute
// the actual motor CRC without telling either receiver that this is a test.
void set_hip(Exchange &e, int q_mrad) {
  const auto raw = uint32_t(std::lround((1 + q_mrad * 6.33) * 32768. / 6283.18));
  e.rx[5] = e.rx[6] = 0;
  for (unsigned i = 0; i < 4; ++i) e.rx[7+i] = uint8_t(raw >> (8*i));
  m22::seal_feedback(e.rx);
}

void travel_trial(uint8_t board, unsigned elapsed, int from, int to, bool allowed) {
  Rig x(board);
  x.service(first);
  x.command(1, first);
  auto initial = x.start(0, first, false);
  x.transmit(initial, first);
  set_hip(initial[0], from);
  for (const auto &e : initial) CHECK(x.receive(e, first+100) == HN_SERIAL_COMPLETE);
  for (unsigned i = 1; i < 3; ++i) x.complete(i, first+110*i, false);
  const auto t = first+elapsed;
  x.service(t);
  x.command(2, t);
  auto wave = x.start(0, t, false);
  x.transmit(wave, t);
  set_hip(wave[0], to);
  // Vary callback latency so it cannot give extra budget or shrink it.
  const auto event = t + (allowed ? 83 : 249);
  CHECK(x.receive(wave[0], event) == (allowed ? HN_SERIAL_COMPLETE : HN_SERIAL_FAULT));
  if (allowed) {
    CHECK(x.c.stop == HN_RUN && x.c.measured[0].q_mrad == to);
  } else {
    CHECK(x.c.stop == HN_BAD_REPLY && x.c.detail == HN_MOTOR_RANGE && x.c.failed_slot == 0);
    CHECK(x.c.measured[0].q_mrad == from && x.c.confirmed == 1 && !x.c.motion.answered);
    CHECK(x.b.catch_requested && x.b.requested_us == event);
    x.soft_abort();
  }
}

void travel_guard(uint8_t board) {
  travel_trial(board, 20000, -950, 950, false);
  travel_trial(board, 20000, 950, -950, false);
  for (const unsigned dt : {10000u, 20000u, 30000u}) {
    const int limit = int(30 * dt / 1000) + 1;
    travel_trial(board, dt, 0, limit, true);
    travel_trial(board, dt, 0, limit+1, false);
  }
  // Local support inherits the last host samples. A pose can be within
  // the support envelope yet unreachable in the first sub-ms handover.
  Rig x(board);
  x.prime();
  const uint32_t t = first+350;
  hn_board_can_error(&x.b, HN_FDCAN_BUS_OFF, t);
  CHECK(x.b.support.active && !x.b.catch_requested);
  x.flush();
  auto wave = x.start(0, t+250, true);
  x.transmit(wave, t+250);
  set_hip(wave[0], 100);
  CHECK(x.receive(wave[0], t+350) == HN_SERIAL_FAULT);
  CHECK(!x.b.support.active && x.b.support.detail == HN_MOTOR_RANGE && x.b.catch_requested);
  CHECK(x.c.stop == HN_IO_FAULT && x.c.confirmed == 1);
  x.locked();
}

void gate(uint8_t board, const std::string &name, std::ostream &out) {
  Rig x(board);
  auto &b = x.b;
  if (name != "missing") x.prime(name == "invalid");
  const auto event = name == "stale" ? second+3000 : second;
  x.service(event, name == "no_power" ? 0 : name == "old_power" ? second-2000 : event);
  if (name == "mixed" || name == "dma") {
    x.command(2, event);
    auto wave = x.start(0, event, false);
    x.transmit(wave, event);
    if (name == "mixed") CHECK(x.receive(wave[0], event+100) == HN_SERIAL_COMPLETE);
    else CHECK(hn_board_irq(&b, x.port(0), wave[0].tx.ticket, HN_UART_ERROR, event+60) == HN_UART_FAULT);
  }
  if (name != "dma") hn_board_can_error(&b, name == "loss" ? HN_FDCAN_LOSS : HN_FDCAN_BUS_OFF, b.now_us);
  const bool rail_fault = name == "no_power" || name == "old_power";
  CHECK(x.c.stop == (rail_fault ? HN_INTERLOCK : HN_IO_FAULT) && !b.support.active);
  CHECK(b.catch_requested == (name != "missing"));
  if (b.catch_requested) CHECK(b.requested_us == x.c.stopped_us);
  const auto requested = b.requested_us;
  x.locked();
  // A fresh power observation and a second CAN error cannot upgrade a stop.
  hn_board_can_error(&b, HN_FDCAN_BUS_OFF, b.now_us);
  x.locked();
  CHECK(b.requested_us == requested);
  x.record(out, name);
}

void transition(uint8_t board, const std::string &name, std::ostream &out) {
  Rig x(board);
  auto &b = x.b;
  x.prime();
  const auto old = x.interrupt();
  if (name == "hold" || name == "missed_round" || name == "power_expired") {
    for (unsigned i = 0; i < 3; ++i) x.complete(i, local+110*i, true);
    CHECK(b.support.active && b.support.round.answered == HN_ALL_AXES && b.support.completed == 1);
    CHECK(b.support.phase == HN_SUPPORT_SETTLE);
    if (name == "hold") {
      bool lowered = false;
      for (unsigned n = 1; n < 150; ++n) {
        const auto t = local + n*HN_SUPPORT_PERIOD_US;
        const auto seq = b.support.round.seq;
        const auto phase = b.support.phase;
        x.service(t);
        hn_transmission early{};
        CHECK(!hn_board_support_take(&b, x.port(0), t-1, &early) && !early.bus);
        for (unsigned i = 0; i < 3; ++i) x.complete(i, t+110*i, true);
        CHECK(b.support.active && b.support.round.seq > seq && b.support.round.answered == HN_ALL_AXES);
        CHECK(b.support.completed == n+1 && b.support.phase >= phase);
        lowered |= b.support.phase == HN_SUPPORT_LOWER;
      }
      CHECK(lowered && b.support.phase == HN_SUPPORT_HOLD && !x.c.brake.sent);
      CHECK(!hn_board_stage(&b, 1, b.now_us) && !hn_board_arm(&b, true, b.now_us));
    } else if (name == "power_expired") {
      x.service(second+HN_SERVICE_US, 0);
      hn_board_watch(&b, second+HN_POWER_FRESH_US-1);
      CHECK(b.support.active);
      hn_board_watch(&b, second+HN_POWER_FRESH_US);
      CHECK(!b.runtime.watchdog && !b.support.active);
      x.locked();
    } else {
      x.service(local+24000);
      x.soft_abort();
    }
  } else {
    const auto wave = x.start(0, local, true);
    if (name == "interlock") {
      hn_board_interlock(&b, true, local+1);
      hn_board_interlock(&b, false, local+2);
    } else if (name == "rail") {
      hn_board_power(&b, false, local+1);
    } else if (name == "watchdog") {
      hn_board_watch(&b, second + HN_WATCHDOG_US);
      CHECK(b.runtime.watchdog);
    } else if (name == "old_host") {
      CHECK(old[0].tx.ticket.seq != wave[0].tx.ticket.seq);
      CHECK(hn_board_irq(&b, x.port(0), old[0].tx.ticket, HN_UART_DMA_DONE, local+40) == HN_UART_FAULT);
    } else {
      CHECK(hn_board_irq(&b, x.port(0), wave[0].tx.ticket, HN_UART_ERROR, local+1) == HN_UART_FAULT);
    }
    if (name == "old_host" || name == "local_dma") x.soft_abort();
    else {
      x.locked();
      CHECK(b.runtime.inhibited);
    }
  }
  CHECK(x.c.stop == HN_IO_FAULT && x.c.confirmed == 1 && x.c.rx.accepted == 2);
  CHECK(x.c.motion.sent == 0x249 && !x.c.motion.answered && !x.c.rx.bound);
  x.record(out, name);
}
}  // namespace

int main(int argc, char **argv) {
  try {
    CHECK(argc == 2);
    std::ofstream out(argv[1]);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    unsigned axes = 0, gates = 0;
    for (uint8_t board : {HN_PCBA, HN_R7}) {
      rail_monitor(board);
      handover_transport(board);
      implausible_measurement(board, 0, 0, true);
      travel_guard(board);
      for (const auto &name : {"seq", "boot", "mcu_boot", "generation", "fifo", "busy", "range",
                               "early", "stale", "old_power", "cut", "can", "interlock"})
        handover(board, name);
      for (unsigned slot = 0; slot < HN_AXES; ++slot) {
        for (unsigned field = 0; field < 3; ++field)
          implausible_measurement(board, slot, field, false);
        for (const auto &name : {"crc", "motor_error", "timeout"}) {
          axis_trial(board, slot, name, out);
          ++axes;
        }
      }
      for (const auto &name : {"missing", "no_power", "old_power", "invalid", "stale", "mixed", "loss", "dma"}) {
        gate(board, name, out);
        ++gates;
      }
      for (const auto &name : {"hold", "missed_round", "power_expired", "interlock", "rail", "watchdog",
                               "old_host", "local_dma"}) {
        transition(board, name, out);
        ++gates;
      }
    }
    out.close();
    std::cout << "M38 rail monitor passed on PCBA and R7\n";
    std::cout << "SIM measurement rejection passed: 74 CRC-valid faults and latched support requests\n";
    std::cout << "M45 IF-12 host handover passed on PCBA and R7\n";
    std::cout << "M30 support SIM passed: " << axes << " axis and " << gates << " system trials\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
