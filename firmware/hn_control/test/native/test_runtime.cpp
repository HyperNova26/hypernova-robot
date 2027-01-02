// SPDX-License-Identifier: Apache-2.0
// M28 SIM. Exercise the dispatcher with real IF-12 bytes and four independent
// in-memory motor buses. All timestamps below are injected, never wall time.
#include "hn_runtime.h"
#include "virtual_motor.hpp"

#include <array>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error( \
    std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #x); } while (0)
constexpr uint64_t boot = 1000000, first = boot + 300, service = boot + 1000;
constexpr uint64_t deadline = service + HN_WATCHDOG_US;
using Batch = std::array<hn_frame, HN_LEGS>;

struct Packet {
  hn_ticket ticket{};
  uint8_t rx[HN_MOTOR_RX_LEN]{};
};

struct Rig {
  hn_runtime r{};
  hn_control &c = r.control;
  hn_identity id;
  m22::VirtualMotor motors[HN_AXES]{};
  uint32_t reports = 0;

  explicit Rig(uint8_t board, bool prearm_fragment = false)
  : id{board, board == HN_R7 ? HN_CONFIG_R7 : HN_CONFIG_PCBA, 11, 22, 1} {
    for (unsigned i = 0; i < HN_AXES; ++i) motors[i] = m22::standing_motor(i);
    CHECK(hn_runtime_boot(&r, id, boot));
    if (prearm_fragment) {
      CHECK(hn_runtime_receive(&r, &batch(1)[2], boot) == HN_BLOCKED);
      CHECK(!c.rx.next_part && !c.rx.ready && !c.rx.accepted && !c.rx.applied);
    }
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      CHECK(!hn_runtime_arm(&r, true, boot));
      CHECK(hn_runtime_flushed(&r, leg, boot));
    }
    CHECK(!hn_runtime_arm(&r, true, boot + HN_REPLY_US - 1));
    CHECK(!hn_runtime_arm(&r, false, boot + HN_REPLY_US));
    CHECK(hn_runtime_arm(&r, true, boot + HN_REPLY_US));
  }

  Batch batch(uint32_t seq, uint32_t until = 1040) const {
    hn_target q[HN_AXES]{};
    for (unsigned i = 0; i < HN_AXES; ++i) {
      const int hip = i / 3 % 2 ? -100 : 100;
      q[i] = {int16_t(i % 3 == 0 ? hip : i % 3 == 1 ? 800 : -1500), 0, 0, 2500, 500};
    }
    Batch frames{};
    hn_message m{};
    m.identity = id;
    m.kind = HN_CMD;
    m.mode = HN_ACTIVE;
    m.seq = seq;
    m.body.cmd.deadline_ms = until;
    m.body.cmd.group_crc = hn_group_crc(q);
    for (m.part = 0; m.part < HN_LEGS; ++m.part) {
      for (unsigned j = 0; j < 3; ++j) m.body.cmd.axes[j] = q[3 * m.part + j];
      CHECK(hn_encode(&m, &frames[m.part]));
    }
    return frames;
  }

  void signal(uint8_t kind, uint64_t t) {
    hn_message m{};
    hn_frame f{};
    m.identity = id;
    m.kind = kind;
    m.seq = 20;
    CHECK(hn_encode(&m, &f) && hn_runtime_receive(&r, &f, t) == HN_OK);
  }

  void begin(uint32_t seq, uint64_t t) {
    for (const auto &f : batch(seq)) CHECK(hn_runtime_receive(&r, &f, t) == HN_OK);
    CHECK(c.rx.accepted == seq && hn_runtime_begin(&r, t));
  }

  Packet launch(unsigned slot, uint64_t t, bool brake = false) {
    hn_transmission tx{};
    CHECK(hn_runtime_take(&r, slot / 3, brake, t, &tx));
    Packet p{tx.ticket};
    CHECK(tx.bus && tx.ticket.slot == slot && hn_same_identity(tx.ticket.identity, id));
    CHECK(tx.ticket.seq == (brake ? 0 : c.motion.seq) && tx.ticket.mode == (brake ? 0 : 1));
    CHECK(motors[slot].exchange(tx.bytes, sizeof tx.bytes, p.rx, sizeof p.rx, 0, t));
    CHECK(motors[slot].last.mode == tx.ticket.mode);
    CHECK(!hn_runtime_take(&r, slot / 3, brake, t, &tx) && !tx.bus && !tx.bytes[0]);
    return p;
  }

  // Every normal reply is split 8+8. Never complete an axis from a prefix.
  void prefix(const Packet &p, uint64_t t) {
    const unsigned leg = p.ticket.slot / 3;
    CHECK(hn_runtime_rx(&r, leg, p.ticket, t, p.rx, 8, false, false, t) == HN_SERIAL_PARTIAL);
    const auto &round = p.ticket.mode ? c.motion : c.brake;
    CHECK(!(round.answered & (1u << p.ticket.slot)) && r.bus[leg].used == 8);
  }

  hn_serial_result finish(const Packet &p, uint64_t captured, uint64_t t,
                          size_t length = 8, bool error = false) {
    return hn_runtime_rx(&r, p.ticket.slot / 3, p.ticket, captured, p.rx + 8, length, true, error, t);
  }

  // Leave just the selected leg's final chunk outstanding.
  Packet wave(unsigned motor, uint64_t t, unsigned victim = HN_NO_AXIS, bool brake = false) {
    Packet packets[HN_LEGS];
    for (unsigned i = 0; i < HN_LEGS; ++i) packets[i] = launch(3 * i + motor, t, brake);
    for (const auto &p : packets) prefix(p, t + 70);
    for (const auto &p : packets)
      if (p.ticket.slot != victim) CHECK(finish(p, t + 100, t + 100) == HN_SERIAL_COMPLETE);
    return victim == HN_NO_AXIS ? Packet{} : packets[victim / 3];
  }

  void report(uint64_t t, bool valid, bool fault) {
    hn_frame frames[1 + HN_LEGS];
    hn_message m{};
    CHECK(hn_runtime_report(&r, ++reports, t, frames) && hn_decode(frames, &m));
    CHECK(m.kind == HN_STATUS && m.seq == reports && hn_same_identity(m.identity, id));
    CHECK(m.body.status.applied == c.confirmed && m.body.status.accepted == c.rx.accepted);
    CHECK(bool(m.body.status.fault_bits) == fault);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      CHECK(hn_decode(&frames[leg + 1], &m) && m.kind == HN_FB && m.part == leg);
      CHECK(m.seq == reports && hn_same_identity(m.identity, id));
      CHECK(m.body.fb.valid == (valid ? 7 : 0));
    }
  }

  void prime() {
    begin(1, first);
    for (unsigned i = 0; i < 3; ++i) wave(i, first + 110 * i);
    CHECK(c.confirmed == 1 && c.motion.answered == HN_ALL_AXES);
    report(first + 320, true, false);
    CHECK(hn_runtime_service(&r, service));
  }

  void blocked(uint64_t t, bool fault = true) {
    const auto reason = c.stop;
    const auto accepted = c.rx.accepted;
    CHECK(r.halted && !r.armed && reason != HN_RUN && !c.busy);
    CHECK(!c.rx.bound && !c.rx.ready && !c.rx.active);
    CHECK(!hn_runtime_arm(&r, true, t) && !hn_runtime_begin(&r, t));
    CHECK(!hn_runtime_boot(&r, id, t));
    for (const auto &f : batch(9)) CHECK(hn_runtime_receive(&r, &f, t) == HN_BLOCKED);
    hn_transmission tx{};
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      CHECK(!hn_runtime_take(&r, leg, false, t, &tx) && !tx.bus && !tx.bytes[0]);
      if (r.inhibited) CHECK(!hn_runtime_take(&r, leg, true, t, &tx));
    }
    CHECK(c.rx.accepted == accepted && c.stop == reason);
    report(t, false, fault);
  }

  void record(std::ostream &out, const std::string &name, unsigned slot) const {
    out << "{\"board\":\"" << (id.board == HN_R7 ? "R7" : "PCBA") << "\",\"case\":\"" << name
        << "\",\"slot\":" << slot << ",\"us\":" << r.now_us << ",\"stop\":" << c.stop
        << ",\"watchdog\":" << r.watchdog << ",\"inhibited\":" << r.inhibited
        << ",\"accepted\":" << c.rx.accepted << ",\"confirmed\":" << c.confirmed
        << ",\"sent\":" << c.motion.sent << ",\"answered\":" << c.motion.answered
        << ",\"brake_sent\":" << c.brake.sent << ",\"brake_answered\":" << c.brake.answered
        << ",\"brake_failed\":" << c.brake_failed << "}\n";
  }
};

void motion(uint8_t board, unsigned slot, const std::string &name, std::ostream &out) {
  Rig x(board);
  x.prime();
  const unsigned motor = slot % 3;
  // Even with normal events at +100 us the last foreground service must age.
  const uint64_t t = name == "watchdog" ? deadline - 125 : service + 50 + 110 * motor;
  const uint64_t start = t - 110 * motor;
  x.begin(2, start);
  for (unsigned i = 0; i < motor; ++i) x.wave(i, start + 110 * i);
  auto p = x.wave(motor, t, slot);
  auto &r = x.r;
  auto &c = x.c;
  CHECK(c.last_seq[slot] == 1 && c.confirmed == 1);
  const auto mask = c.motion.sent;
  CHECK((mask & (1u << slot)) && c.motion.answered == (mask ^ (1u << slot)));
  if (name == "delayed") {
    // A queued old-boot callback does not consume the current half-frame.
    auto old = p;
    ++old.ticket.identity.mcu_boot;
    CHECK(x.finish(old, t + 100, t + 100) == HN_SERIAL_STALE);
    CHECK(x.finish(p, t + 100, t + 249) == HN_SERIAL_COMPLETE);
    for (unsigned i = motor + 1; i < 3; ++i) x.wave(i, t + 260 + 110 * (i - motor - 1));
    CHECK(c.stop == HN_RUN && c.confirmed == 2 && c.motion.answered == HN_ALL_AXES);
    x.report(r.now_us, true, false);
    return x.record(out, name, slot);
  }
  if (name == "watchdog") {
    x.signal(HN_HOST_HB, deadline - 1);
    CHECK(!r.watchdog && !hn_runtime_service(&r, deadline));
    CHECK(r.watchdog && r.tripped_us == deadline && r.inhibited && c.stop == HN_INTERLOCK);
  } else if (name == "interlock") {
    hn_runtime_interlock(&r, true, t + 101);
    hn_runtime_interlock(&r, false, t + 102);
    CHECK(r.inhibited && c.stop == HN_INTERLOCK);
  } else if (name == "stop") {
    x.signal(HN_STOP, t + 101);
    CHECK(c.stop == HN_CUT);
  } else if (name == "loss" || name == "late") {
    hn_runtime_watch(&r, t + 249);
    CHECK(c.stop == HN_RUN && c.busy);
    if (name == "loss") hn_runtime_watch(&r, t + 250);
    else CHECK(x.finish(p, t + 100, t + 250) == HN_SERIAL_TIMEOUT);
    CHECK(c.stop == (name == "loss" ? HN_NO_REPLY : HN_LATE_REPLY));
  } else {
    auto bad = p;
    if (name == "crc") bad.rx[8] ^= 1;
    if (name == "descriptor") ++bad.ticket.seq;
    CHECK(x.finish(bad, t + (name == "early" ? 82 : 100), t + 100,
                   name == "short" ? 7 : 8, name == "overrun") == HN_SERIAL_FAULT);
    CHECK(c.stop == (name == "crc" ? HN_BAD_REPLY : HN_IO_FAULT));
    if (name == "crc") CHECK(c.detail == HN_MOTOR_CRC);
  }
  CHECK(x.finish(p, t + 100, r.now_us + 1) != HN_SERIAL_COMPLETE);
  CHECK(c.confirmed == 1 && c.last_seq[slot] == 1 && c.rx.accepted == 2);
  CHECK(c.motion.sent == mask && c.motion.answered == (mask ^ (1u << slot)));
  x.blocked(r.now_us, name != "stop");
  x.record(out, name, slot);
}

void brake(uint8_t board, unsigned slot, const std::string &name, std::ostream &out) {
  Rig x(board);
  x.prime();
  x.signal(HN_STOP, service);
  hn_transmission tx{};
  for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
    CHECK(!hn_runtime_take(&x.r, leg, true, service, &tx));
    CHECK(hn_runtime_flushed(&x.r, leg, service));
  }
  CHECK(!hn_runtime_take(&x.r, 0, true, service + 249, &tx) && !x.c.brake.sent);
  uint64_t t = service + 250;
  for (unsigned i = 0; i < 3; ++i) {
    if (i == slot % 3) {
      auto p = x.wave(i, t, slot, true);
      if (name == "brake_loss") {
        t += 250;
        hn_runtime_watch(&x.r, t);
      } else if (name == "brake_duplicate") {
        CHECK(x.finish(p, t + 100, t + 100) == HN_SERIAL_COMPLETE);
        t += 101;
        CHECK(hn_runtime_rx(&x.r, slot / 3, p.ticket, t, p.rx, sizeof p.rx, true, false, t)
              == HN_SERIAL_FAULT);
      } else {
        t += 100;
        if (name == "brake_crc") p.rx[10] ^= 1;
        CHECK(x.finish(p, t, t, 8, name == "brake_overrun") == HN_SERIAL_FAULT);
      }
      const unsigned leg = slot / 3;
      CHECK(x.c.brake_failed == (1u << slot) && x.c.stop == HN_CUT);
      CHECK(hn_runtime_flushed(&x.r, leg, t));
      CHECK(x.finish(p, t, t + 20) == HN_SERIAL_STALE);
      CHECK(!hn_runtime_take(&x.r, leg, true, t + 269, &tx));
      t += 270;  // A late callback restarts the entire quiet interval.
    } else {
      x.wave(i, t, HN_NO_AXIS, true);
      t += 110;
    }
  }
  const unsigned answered = name == "brake_duplicate" ? unsigned(HN_ALL_AXES) : (HN_ALL_AXES ^ (1u << slot));
  CHECK(x.c.brake.sent == HN_ALL_AXES && x.c.brake.answered == answered);
  CHECK(x.c.brake_failed == (1u << slot) && x.c.confirmed == 1);
  x.blocked(t);
  x.record(out, name, slot);
}

void gate(uint8_t board, const std::string &name, std::ostream &out) {
  Rig x(board, name == "prearm_replay" || name == "prearm_fresh");
  auto &r = x.r;
  if (name == "prearm_replay" || name == "prearm_fresh") {
    // A pre-grant fragment retires its entire sequence, even if the first
    // fragment arrives later with a valid group CRC and unexpired lease.
    if (name == "prearm_replay") {
      CHECK(hn_runtime_receive(&r, &x.batch(1)[0], first) == HN_ORDER);
      CHECK(!x.c.rx.accepted && !x.c.rx.applied && !x.c.motion.sent);
      x.blocked(first);
    } else {
      x.begin(2, first);
      for (unsigned i = 0; i < 3; ++i) x.wave(i, first + 110 * i);
      CHECK(x.c.confirmed == 2 && x.c.motion.answered == HN_ALL_AXES);
      x.report(first + 320, true, false);
    }
    return x.record(out, name, HN_NO_AXIS);
  }
  x.prime();
  const auto group = x.batch(2, 1002);
  if (name == "clock_reversed") {
    hn_runtime_watch(&r, service + 42);
    hn_runtime_watch(&r, service + 41);
    CHECK(r.clock_fault && r.inhibited && !hn_runtime_service(&r, service + 43));
    CHECK(!hn_runtime_flushed(&r, 0, service + 44));
  } else if (name == "late_wake") {
    hn_runtime_watch(&r, deadline + 12000);
    CHECK(!hn_runtime_service(&r, deadline + 12001));
    CHECK(r.watchdog && r.inhibited && r.tripped_us == deadline && r.serviced_us == service);
  } else if (name == "cut_interlock" || name == "cut_watchdog") {
    x.signal(HN_STOP, service);
    if (name == "cut_watchdog") {
      hn_runtime_watch(&r, deadline);
      CHECK(r.watchdog && r.tripped_us == deadline);
    } else {
      hn_runtime_interlock(&r, true, service + 1);
      hn_runtime_interlock(&r, false, service + 2);
    }
    CHECK(r.inhibited && x.c.stop == HN_CUT);
  } else {
    const bool partial = name == "partial_expiry" || name == "supersede";
    for (unsigned i = 0; i < (partial ? 2u : 4u); ++i)
      CHECK(hn_runtime_receive(&r, &group[i], service) == HN_OK);
    if (name == "partial_expiry" || name == "ready_expiry") {
      x.signal(HN_HOST_HB, service + 999);
      hn_runtime_watch(&r, service + 1000);
    } else {
      auto next = x.batch(3)[0];
      if (name == "corrupt_queued") next.data[34] ^= 1;
      CHECK(hn_runtime_receive(&r, &next, service) == (name == "corrupt_queued" ? HN_BAD_FRAME : HN_ORDER));
    }
    CHECK(x.c.rx.accepted == (partial ? 1u : 2u) && x.c.rx.applied == 1 && !r.watchdog);
  }
  CHECK(x.c.confirmed == 1);
  x.blocked(r.now_us);
  x.record(out, name, HN_NO_AXIS);
}
}  // namespace

int main(int argc, char **argv) {
  try {
    CHECK(argc == 2);
    std::ofstream out(argv[1]);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    unsigned motion_count = 0, brake_count = 0, gates = 0;
    for (uint8_t board : {HN_PCBA, HN_R7}) {
      for (unsigned slot = 0; slot < HN_AXES; ++slot) {
        for (const auto &name : {"delayed", "early", "late", "loss", "crc", "descriptor", "overrun",
                                 "short", "interlock", "stop", "watchdog"}) {
          motion(board, slot, name, out);
          ++motion_count;
        }
        for (const auto &name : {"brake_loss", "brake_crc", "brake_overrun", "brake_duplicate"}) {
          brake(board, slot, name, out);
          ++brake_count;
        }
      }
      for (const auto &name : {"partial_expiry", "ready_expiry", "supersede", "replace_queued",
                               "corrupt_queued", "cut_interlock", "cut_watchdog", "clock_reversed",
                               "late_wake", "prearm_replay", "prearm_fresh"}) {
        gate(board, name, out);
        ++gates;
      }
    }
    out.close();
    std::cout << "M28 runtime SIM passed: " << motion_count << " motion, " << brake_count
              << " brake, " << gates << " input and inhibit checks\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
