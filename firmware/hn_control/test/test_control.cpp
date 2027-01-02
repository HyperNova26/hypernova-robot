// SPDX-License-Identifier: Apache-2.0
// Faults exercise the C core through encoded IF-12 and GO bytes only.
#include "hn_control.h"
#include "virtual_motor.hpp"

#include <array>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error( \
    std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #x); } while (0)

using Targets = std::array<hn_target, HN_AXES>;
using Group = std::array<hn_frame, HN_LEGS>;
constexpr uint64_t start = 1000000, next = start + 20000;

Targets nominal() {
  Targets q{};
  for (unsigned i = 0; i < q.size(); ++i) {
    int hip = i / 3 % 2 ? -100 : 100;
    q[i] = {int16_t(i % 3 == 0 ? hip : i % 3 == 1 ? 800 : -1500), 0, 0, 2500, 500};
  }
  return q;
}

Group command(hn_identity id, uint32_t seq, const Targets &q = nominal(), uint32_t until = 1070) {
  Group frames{};
  hn_message m{};
  m.identity = id;
  m.kind = HN_CMD;
  m.mode = HN_ACTIVE;
  m.seq = seq;
  m.body.cmd.deadline_ms = until;
  m.body.cmd.group_crc = hn_group_crc(q.data());
  for (m.part = 0; m.part < HN_LEGS; ++m.part) {
    for (unsigned j = 0; j < 3; ++j) m.body.cmd.axes[j] = q[3 * m.part + j];
    CHECK(hn_encode(&m, &frames[m.part]));
  }
  return frames;
}

struct Packet {
  hn_transmission tx{};
  uint8_t rx[HN_MOTOR_RX_LEN]{};
};

struct Rig {
  hn_identity id;
  hn_control c{};
  m22::VirtualMotor motors[HN_AXES]{};

  explicit Rig(uint8_t board)
  : id{board, board == HN_PCBA ? HN_CONFIG_PCBA : HN_CONFIG_R7, 11, 22, 1} {
    for (unsigned i = 0; i < HN_AXES; ++i) motors[i] = m22::standing_motor(i);
    CHECK(hn_control_bind(&c, id, start));
  }

  hn_result input(const hn_frame &f, uint64_t t) { return hn_control_receive(&c, &f, t); }

  void begin(uint32_t seq, uint64_t t, uint32_t until = 1070) {
    for (const auto &f : command(id, seq, nominal(), until)) CHECK(input(f, t) == HN_OK);
    CHECK(c.rx.ready && c.rx.accepted == seq && hn_control_begin(&c, t));
    CHECK(c.busy && c.motion.seq == seq && c.motion.sent == 0);
  }

  Packet launch(unsigned slot, uint64_t t, bool brake = false, uint8_t error = 0) {
    Packet p;
    auto send = brake ? hn_control_brake : hn_control_take;
    CHECK(send(&c, slot / 3, t, &p.tx));
    CHECK(p.tx.ticket.slot == slot && p.tx.ticket.mode == (brake ? 0 : 1));
    CHECK(hn_same_identity(p.tx.ticket.identity, c.rx.identity));
    CHECK(p.tx.ticket.seq == (brake ? 0 : c.motion.seq));
    CHECK(motors[slot].exchange(p.tx.bytes, sizeof p.tx.bytes, p.rx, sizeof p.rx, error, t));
    CHECK(motors[slot].last.mode == p.tx.ticket.mode);
    hn_transmission pending = p.tx;
    CHECK(!send(&c, slot / 3, t, &pending) && !pending.bus && !pending.bytes[0]);
    return p;
  }

  bool reply(const Packet &p, uint64_t t, unsigned len = HN_MOTOR_RX_LEN) {
    return hn_control_reply(&c, p.tx.ticket.slot / 3, p.tx.ticket, p.rx, len, t);
  }

  void wave(unsigned motor, uint64_t t, bool brake = false, unsigned latency = 100) {
    Packet replies[HN_LEGS];
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
      replies[leg] = launch(3 * leg + motor, t, brake);
    for (const auto &p : replies) CHECK(reply(p, t + latency));
  }

  void complete() {
    begin(1, start);
    for (unsigned i = 0; i < 3; ++i) wave(i, start + i * 110);
    CHECK(!c.busy && c.confirmed == 1 && c.motion.answered == HN_ALL_AXES);
    CHECK(c.measured[2].q_mrad != c.rx.output[2].q_mrad);
  }

  void cut(uint64_t t) {
    hn_message m{};
    m.identity = id;
    m.seq = 99;
    m.kind = HN_STOP;
    hn_frame f{};
    CHECK(hn_encode(&m, &f) && input(f, t) == HN_OK);
    CHECK(c.stop == HN_CUT);
  }

  void blocked(uint64_t t) {
    CHECK(!c.rx.bound && !c.rx.active && !c.rx.ready && !c.busy);
    CHECK(!hn_control_begin(&c, t));
    for (const auto &f : command(id, 30)) CHECK(input(f, t) == HN_BLOCKED);
    CHECK(!hn_control_bind(&c, id, t));
    hn_transmission tx{};
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
      CHECK(!hn_control_take(&c, leg, t, &tx) && !tx.bus && !tx.bytes[0]);
    hn_frame frames[5];
    CHECK(hn_control_report(&c, 1, t, frames));
    hn_message m{};
    CHECK(hn_decode(&frames[0], &m) && m.body.status.applied == c.confirmed);
    CHECK(bool(m.body.status.fault_bits) == (c.stop != HN_CUT || c.interlocked || c.brake_failed));
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      CHECK(hn_decode(&frames[leg + 1], &m) && !m.body.fb.valid);
      for (unsigned j = 0; j < 3; ++j)
        CHECK(m.body.fb.axes[j].fault == (3 * leg + j == c.failed_slot ? c.motor_fault : 0));
    }
  }
};

struct Fault {
  const char *name;
  hn_stop_reason reason;
  hn_motor_result detail = HN_MOTOR_OK;
};

constexpr Fault faults[] = {
  {"crc", HN_BAD_REPLY, HN_MOTOR_CRC}, {"short", HN_BAD_REPLY, HN_MOTOR_LENGTH},
  {"id", HN_BAD_REPLY, HN_MOTOR_ID}, {"mode", HN_BAD_REPLY, HN_MOTOR_MODE},
  {"motor", HN_BAD_REPLY, HN_MOTOR_FAULT}, {"range", HN_BAD_REPLY, HN_MOTOR_RANGE},
  {"duplicate", HN_DUPLICATE}, {"wrong_bus", HN_MISMATCH}, {"old_seq", HN_MISMATCH},
  {"early", HN_EARLY_REPLY}, {"late", HN_LATE_REPLY}, {"loss", HN_NO_REPLY}
};

void inject(uint8_t board, unsigned slot, Fault fault, std::ostream &log) {
  Rig r(board);
  auto &c = r.c;
  const unsigned leg = slot / 3, motor = slot % 3;
  const std::string name = fault.name;
  r.complete();
  r.begin(2, next);
  for (unsigned j = 0; j < motor; ++j) r.wave(j, next + 110 * j);
  const uint64_t t = next + 110 * motor;
  Packet packets[HN_LEGS];
  for (unsigned b = 0; b < HN_LEGS; ++b)
    packets[b] = r.launch(3 * b + motor, t, false, b == leg && name == "motor" ? 4 : 0);
  auto p = packets[leg];
  // While one bus is silent, the others can continue up to the first timeout.
  if (name == "loss" || name == "late") {
    for (unsigned b = 0; b < HN_LEGS; ++b)
      if (b != leg) CHECK(r.reply(packets[b], t + 100));
    for (unsigned j = motor + 1; j < 3; ++j) {
      const uint64_t when = next + 110 * j;
      for (unsigned b = 0; b < HN_LEGS; ++b)
        if (b != leg) packets[b] = r.launch(3 * b + j, when);
      if (when + 100 < t + HN_REPLY_US) {
        for (unsigned b = 0; b < HN_LEGS; ++b)
          if (b != leg) CHECK(r.reply(packets[b], when + 100));
      }
    }
    hn_control_tick(&c, t + HN_REPLY_US - 1);
    CHECK(c.busy && c.stop == HN_RUN);
    if (name == "loss") hn_control_tick(&c, t + HN_REPLY_US);
    else CHECK(!r.reply(p, t + HN_REPLY_US));
  } else if (name == "wrong_bus") {
    CHECK(!hn_control_reply(&c, (leg + 1) % 4, p.tx.ticket, p.rx, sizeof p.rx, t + 100));
  } else {
    if (name == "duplicate") CHECK(r.reply(p, t + 100));
    if (name == "old_seq") --p.tx.ticket.seq;
    if (name == "id") p.rx[2] ^= 1;
    if (name == "mode") p.rx[2] = uint8_t(0x20 | motor);
    if (name == "range") p.rx[10] = 0x7f;
    m22::seal_feedback(p.rx);
    if (name == "crc") p.rx[8] ^= 0x10;
    CHECK(!r.reply(p, t + (name == "early" ? HN_WIRE_US - 1 : 100), name == "short" ? 15 : 16));
  }
  CHECK(c.stop == fault.reason && c.detail == fault.detail && c.failed_slot == slot);
  CHECK(c.motor_fault == (name == "motor" ? 4 : 0));
  CHECK(c.confirmed == 1 && c.rx.accepted == 2 && c.rx.applied == 2);
  const auto sent = c.motion.sent, answered = c.motion.answered;
  for (unsigned i = 0; i < HN_AXES; ++i) {
    const bool other = (name == "loss" || name == "late") && i / 3 != leg;
    const bool dispatched = i % 3 <= motor || other;
    const bool valid = i % 3 < motor || (i == slot && name == "duplicate") ||
        (other && i % 3 <= motor + 1);
    CHECK(bool(sent & (1u << i)) == dispatched && bool(answered & (1u << i)) == valid);
    CHECK(r.motors[i].received == 1u + dispatched && c.last_seq[i] == (valid ? 2u : 1u));
    CHECK(c.last_us[i] == (valid ? next : start) + 110 * (i % 3) + 100);
  }
  const auto stopped = c.stopped_us;
  CHECK(!r.reply(packets[leg], stopped + 1));
  r.blocked(stopped + 5);
  CHECK(c.stop == fault.reason && c.motion.sent == sent && c.motion.answered == answered);
  for (unsigned i = 0; i < 3; ++i) r.wave(i, stopped + HN_REPLY_US + i * 110, true);
  CHECK(c.brake.answered == HN_ALL_AXES && !c.brake_failed && c.confirmed == 1);
  log << "{\"board\":\"" << (board == HN_PCBA ? "PCBA" : "R7") << "\",\"case\":\"" << name
      << "\",\"slot\":" << slot << ",\"bus\":\"" << p.tx.bus << "\",\"id\":" << motor
      << ",\"accepted\":" << c.rx.accepted << ",\"confirmed\":" << c.confirmed
      << ",\"sent\":" << sent << ",\"answered\":" << answered << ",\"uncertain\":" << (sent & ~answered)
      << ",\"stop\":" << c.stop << ",\"detail\":" << c.detail << ",\"motor_fault\":" << c.motor_fault
      << ",\"sent_us\":" << t << ",\"stopped_us\":" << stopped
      << ",\"brake_answers\":" << c.brake.answered << ",\"last_us\":[";
  for (unsigned i = 0; i < HN_AXES; ++i) log << (i ? "," : "") << c.last_us[i];
  log << "]}\n";
}

void admission(uint8_t board) {
  // Lose any fragment. Do not send anything or revive a discarded sequence.
  for (unsigned lost = 0; lost < HN_LEGS; ++lost) {
    Rig r(board);
    const auto cmd = command(r.id, 1);
    hn_transmission tx{};
    for (unsigned j = 0; j < cmd.size(); ++j) {
      if (j != lost) r.input(cmd[j], start);
      CHECK(!hn_control_begin(&r.c, start) && !hn_control_take(&r.c, 0, start, &tx));
    }
    CHECK(!r.c.rx.accepted && !r.c.rx.applied && !r.c.motion.sent);
    hn_control_tick(&r.c, start + 70000);
    for (const auto &f : cmd) CHECK(r.input(f, start + 70000) != HN_OK);
  }
  for (unsigned which = 0; which < 4; ++which) {
    Rig r(board);
    auto cmd = command(r.id, 1);
    CHECK(r.input(cmd[0], start) == HN_OK);
    if (which == 0) CHECK(hn_control_receive(&r.c, nullptr, start) == HN_BAD_FRAME);
    if (which == 1) CHECK(r.input(cmd[0], start) == HN_ORDER);
    if (which == 2) {
      cmd[1].data[30] ^= 1;
      CHECK(r.input(cmd[1], start) == HN_BAD_FRAME);
    }
    if (which == 3) {
      auto q = nominal();
      q[4].q_mrad++;
      CHECK(r.input(command(r.id, 1, q)[1], start) == HN_MIXED);
    }
    for (const auto &f : cmd) CHECK(r.input(f, start) != HN_OK);
    CHECK(!hn_control_begin(&r.c, start) && !r.c.rx.accepted);
  }
  for (unsigned slot = 0; slot < HN_AXES; ++slot) {
    for (bool raw : {true, false}) {
      if (!raw && slot % 3 == 0) continue;
      Rig r(board);
      auto q = nominal();
      // The IF-12 endpoints fit, but GO truncation would cross the SIM limit.
      q[slot].q_mrad = raw ? 3000 : slot % 3 == 2 ? -900 : slot < 6 ? 250 : 300;
      for (const auto &f : command(r.id, 1, q)) r.input(f, start);
      CHECK(!hn_control_begin(&r.c, start) && !r.c.motion.sent && !r.c.rx.applied);
      if (raw) CHECK(r.c.stop == HN_LINK_FAULT && !r.c.rx.accepted);
      else CHECK(r.c.stop == HN_WIRE_LIMIT && r.c.failed_slot == slot && r.c.rx.accepted == 1);
      r.blocked(start);
    }
  }
}

void timing(uint8_t board) {
  Rig r(board);
  auto &c = r.c;
  r.begin(1, start);
  auto updated = nominal();
  updated[11].q_mrad = -1300;
  for (const auto &f : command(r.id, 2, updated)) CHECK(r.input(f, start) == HN_OK);
  hn_frame report[5];
  CHECK(!hn_control_report(&c, 1, start, report));
  CHECK(!hn_control_begin(&c, start));
  for (unsigned j = 0; j < 3; ++j) r.wave(j, start + j * 254, false, 249);
  CHECK(c.confirmed == 1 && c.rx.output[11].q_mrad == -1500);
  CHECK(!hn_control_begin(&c, start + 761));
  CHECK(hn_control_begin(&c, start + 762) && c.rx.output[11].q_mrad == -1300);
  for (unsigned j = 0; j < 3; ++j) r.wave(j, start + 762 + j * 88, false, 83);
  CHECK(c.confirmed == 2 && !c.busy);
  hn_control_tick(&c, start + 69999);
  CHECK(c.rx.active);
  hn_control_tick(&c, start + 70000);
  CHECK(c.stop == HN_LINK_FAULT && c.rx.rejection == HN_DEADLINE);
  r.blocked(start + 70000);
  for (unsigned which = 0; which < 5; ++which) {
    Rig x(board);
    hn_transmission tx{};
    if (which == 0) {
      for (const auto &f : command(x.id, 1, nominal(), 1001)) CHECK(x.input(f, start) == HN_OK);
      CHECK(!hn_control_begin(&x.c, start + 1));
    } else {
      x.begin(1, start);
      if (which == 1) CHECK(!hn_control_take(&x.c, 0, start + 741, &tx));
      if (which == 2) hn_control_tick(&x.c, start + 1000);
      if (which == 3) {
        hn_control_tick(&x.c, start + 10);
        hn_control_tick(&x.c, start + 9);
      }
      if (which == 4) hn_control_tick(&x.c, (uint64_t(UINT32_MAX) + 1) * 1000);
    }
    CHECK(!x.c.motion.sent && x.c.stop == (which < 3 ? HN_GROUP_TIMEOUT : HN_TIME_FAULT));
  }
}

// Synthetic independent observations after an explicit local inspection.
hn_recovery stationary(hn_identity observed, uint64_t first) {
  hn_recovery result{observed, {}};
  CHECK(hn_stop_begin(&result.monitor, first, observed.generation, true));
  hn_stop_sample s{};
  s.valid = s.in_limits = true;
  s.axes = HN_ALL_AXES;
  s.feet = 15;
  for (unsigned k = 0; k < HN_STOP_SAMPLES; ++k) {
    s.us = first + k * HN_STOP_STEP_US;
    hn_stop_observe(&result.monitor, &s, s.us);
  }
  CHECK(result.monitor.state == HN_STOP_SUPPORTED);
  return result;
}

void shutdown(uint8_t board) {
  for (unsigned reason = 0; reason < 3; ++reason) {
    Rig r(board);
    auto &c = r.c;
    r.begin(1, start);
    const auto old = r.launch(0, start);
    auto id = r.id;
    ++id.generation;
    CHECK(!hn_control_bind(&c, id, start));
    if (reason == 0) r.cut(start + 40);
    if (reason == 1) {
      hn_control_set_interlock(&c, true, start + 40);
      CHECK(c.stop == HN_INTERLOCK);
    }
    if (reason == 2) {
      auto reboot = r.id;
      ++reboot.mcu_boot;
      CHECK(r.input(command(reboot, 2)[0], start + 40) == HN_SESSION);
      CHECK(c.stop == HN_LINK_FAULT);
    }
    r.blocked(start + 40);
    CHECK(!r.reply(old, start + 100));
    hn_transmission tx{};
    CHECK(!hn_control_brake(&c, 0, start + 289, &tx));
    CHECK(!hn_control_bind(&c, id, start + 290));
    for (unsigned j = 0; j < 3; ++j) r.wave(j, start + 290 + j * 110, true);
    CHECK(!hn_control_bind(&c, id, start + 859));
    hn_control_set_interlock(&c, true, start + 860);
    CHECK(!hn_control_bind(&c, id, start + 860));
    hn_control_set_interlock(&c, false, start + 861);
    hn_control_tick(&c, start + 861);
    CHECK(!c.rx.bound && !hn_control_bind(&c, id, start + 861));
    auto early = stationary(r.id, start + 860);
    CHECK(!hn_control_rearm(&c, id, start + 860 + HN_STOP_WINDOW_US, &early, true));
    auto proof = stationary(r.id, next);
    const auto cleared = next + HN_STOP_WINDOW_US;
    CHECK(!hn_control_rearm(&c, id, cleared, nullptr, true));
    CHECK(!hn_control_rearm(&c, r.id, cleared, &proof, true));
    CHECK(!hn_control_rearm(&c, id, cleared, &proof, false));
    auto wrong = id;
    ++wrong.host_boot;
    CHECK(!hn_control_rearm(&c, wrong, cleared, &proof, true));
    auto foreign = proof;
    ++foreign.observed.mcu_boot;
    CHECK(!hn_control_rearm(&c, id, cleared, &foreign, true));
    foreign = proof;
    foreign.observed.board = board == HN_R7 ? HN_PCBA : HN_R7;
    CHECK(!hn_control_rearm(&c, id, cleared, &foreign, true));
    CHECK(hn_control_rearm(&c, id, cleared, &proof, true));
    CHECK(proof.monitor.state == HN_STOP_CONSUMED);
    CHECK(!c.motion.sent && !c.confirmed && !c.rx.active && !c.last_seq[0]);
    CHECK(r.input(command(r.id, 3)[0], cleared + 1) == HN_SESSION);
    r.id = id;
    const auto renewed = cleared + 20000;
    r.begin(1, renewed, renewed / 1000 + 40);
    const auto fresh = r.launch(0, renewed);
    CHECK(!r.reply(old, renewed + 90) && !c.motion.answered);
    CHECK(r.reply(fresh, renewed + 100) && c.motion.answered == 1);
  }
  for (bool lost : {false, true}) {
    Rig r(board);
    r.complete();
    r.cut(next);
    auto &c = r.c;
    const auto first = r.launch(0, next + 250, true);
    Packet others[HN_LEGS];
    for (unsigned leg = 1; leg < HN_LEGS; ++leg)
      others[leg] = r.launch(leg * 3, next + 250, true);
    for (unsigned leg = 1; leg < HN_LEGS; ++leg) CHECK(r.reply(others[leg], next + 350));
    if (!lost) {
      auto bad = first;
      bad.rx[12] = 4;
      m22::seal_feedback(bad.rx);
      CHECK(!r.reply(bad, next + 350) && !r.reply(first, next + 360));
    }
    hn_control_tick(&c, next + 500);
    CHECK(c.brake_failed == 1 && !(c.brake.answered & 1));
    r.wave(1, next + 500, true);
    r.wave(2, next + 610, true);
    CHECK(c.brake.sent == HN_ALL_AXES && c.brake.answered == HN_ALL_AXES - 1 && c.stop == HN_CUT);
    auto id = r.id;
    ++id.generation;
    CHECK(!hn_control_bind(&c, id, next + 2000));
    auto proof = stationary(r.id, next + 2000);
    CHECK(!hn_control_rearm(&c, id, next + 2000 + HN_STOP_WINDOW_US, &proof, true));
    r.blocked(next + 2000);
  }
  hn_control initial{};
  Rig r(board);
  hn_control_set_interlock(&initial, true, start);
  CHECK(!hn_control_bind(&initial, r.id, start));
  hn_control_set_interlock(&initial, false, start);
  CHECK(hn_control_bind(&initial, r.id, start));
}
}  // namespace

int main(int argc, char **argv) {
  try {
    CHECK(argc == 2);
    std::ofstream log(argv[1]);
    log.exceptions(std::ios::badbit | std::ios::failbit);
    unsigned count = 0;
    for (const auto board : {HN_PCBA, HN_R7}) {
      admission(board);
      timing(board);
      shutdown(board);
      for (unsigned slot = 0; slot < HN_AXES; ++slot) {
        for (const auto &fault : faults) {
          inject(board, slot, fault, log);
          ++count;
        }
      }
    }
    log.close();
    std::cout << "M22 admission, deadlines, shutdown and recovery passed, "
              << count << " injected bus failures passed\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
