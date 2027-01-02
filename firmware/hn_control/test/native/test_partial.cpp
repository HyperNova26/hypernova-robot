// SPDX-License-Identifier: Apache-2.0
// M31 SIM. Independent brake timing on four virtual half-duplex lanes.
#include "hn_board.h"
#include "sim_safety.h"
#include "virtual_motor.hpp"

#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error( \
    std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #x); } while (0)

constexpr uint32_t boot = 1000000, first = boot+1000, second = first+20000;
constexpr int16_t pose[] = {0, 810, -1500};
constexpr unsigned bit(unsigned i) { return 1u << i; }

struct Packet {
  hn_transmission tx{};
  uint8_t rx[HN_MOTOR_RX_LEN]{};
};

struct Rig {
  hn_board b{};
  hn_control &c = b.runtime.control;
  hn_identity id;
  m22::VirtualMotor motors[HN_AXES]{};

  hn_uart_id port(unsigned leg) const { return hn_uart_route(id, leg); }

  explicit Rig(uint8_t board)
  : id{board, board == HN_R7 ? HN_CONFIG_R7 : HN_CONFIG_PCBA, 11, 22, 1} {
    CHECK(hn_board_boot(&b, id, boot));
    for (unsigned i = 0; i < HN_AXES; ++i) {
      const auto *a = hn_lookup_axis(id.board, id.config, i);
      motors[i].id = a->motor_id;
      motors[i].q = (a->zero_mrad + a->direction * 6.33 * pose[i%3]) / 1000.;
    }
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
      CHECK(hn_board_flushed(&b, port(leg), boot));
    hn_sim_supply(&b, boot+250);
    CHECK(hn_board_arm(&b, true, boot+250));
  }

  void service(uint32_t now) {
    while (b.runtime.serviced_us + HN_SERVICE_US <= now) {
      const uint32_t t = b.runtime.serviced_us + HN_SERVICE_US;
      CHECK(hn_board_service(&b, t));
      hn_sim_supply(&b, t);
    }
  }

  void command(uint32_t seq, uint32_t now) {
    service(now);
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

  void irq(const Packet &e, hn_uart_irq event, uint32_t now) {
    const auto ticket = e.tx.ticket;
    CHECK(hn_board_irq(&b, port(ticket.slot/3), ticket, event, now) == HN_UART_OK);
  }

  void deliver(Packet &e, unsigned error) {
    auto &m = motors[e.tx.ticket.slot];
    CHECK(m.exchange(e.tx.bytes, sizeof e.tx.bytes, e.rx, sizeof e.rx, error));
    CHECK(m.last.mode == e.tx.ticket.mode && !m.last.dq && !m.last.tau);
    if (m.last.mode == HN_MOTOR_BRAKE) CHECK(!m.last.q && !m.last.kp && !m.last.kd);
  }

  hn_serial_result reply(const Packet &e, uint32_t now) {
    const auto t = e.tx.ticket;
    return hn_board_rx(&b, port(t.slot/3), t, now, e.rx, sizeof e.rx, true, false, now);
  }

  // Return the bad response last, so the exact host acknowledgment mask
  // is known when the first failure cancels all outstanding descriptors.
  void wave(uint32_t now, unsigned axis, unsigned victim = HN_NO_AXIS, bool error = false) {
    Packet p[HN_LEGS];
    for (unsigned l = 0; l < HN_LEGS; ++l) {
      CHECK(hn_board_take(&b, port(l), false, now, &p[l].tx));
      CHECK(p[l].tx.ticket.slot == 3*l+axis && p[l].tx.ticket.mode == HN_MOTOR_FOC);
    }
    for (const auto &e : p) irq(e, HN_UART_DMA_DONE, now+40);
    for (auto &e : p) {
      irq(e, HN_UART_TC, now+43);
      if (e.tx.ticket.slot != victim || error) deliver(e, e.tx.ticket.slot == victim);
    }
    for (const auto &e : p)
      if (e.tx.ticket.slot != victim) CHECK(reply(e, now+100) == HN_SERIAL_COMPLETE);
    if (error) CHECK(reply(p[victim/3], now+100) == HN_SERIAL_FAULT);
    else if (victim < HN_AXES) {
      hn_board_watch(&b, now+249);
      CHECK(c.busy && !hn_board_partial(&b).catch_requested);
      hn_board_watch(&b, now+250);
    }
  }

  void inject(unsigned slot, bool error) {
    command(1, first);
    for (unsigned axis = 0; axis < 3; ++axis) wave(first+110*axis, axis);
    CHECK(c.confirmed == 1 && c.motion.answered == HN_ALL_AXES);
    CHECK(!hn_board_partial(&b).catch_requested);
    command(2, second);
    for (unsigned axis = 0; axis < slot%3; ++axis) wave(second+110*axis, axis);
    wave(second+110*(slot%3), slot%3, slot, error);
    const auto state = hn_board_partial(&b);
    CHECK(c.stop == (error ? HN_BAD_REPLY : HN_NO_REPLY) && c.failed_slot == slot);
    CHECK(c.motion.sent == (0x249u * (bit(slot%3+1)-1)));
    CHECK(c.motion.answered == (c.motion.sent ^ bit(slot)));
    CHECK(state.catch_requested && state.requested_us == b.now_us && !state.complete);
    CHECK(state.affected == bit(slot) && !state.brake_valid && !state.brake_timeout && !state.silent_legs);
    CHECK(state.motor_errors == (error ? bit(slot) : 0u));
    for (unsigned leg = 0; leg < HN_LEGS; ++leg)
      CHECK(hn_board_flushed(&b, port(leg), b.now_us));
  }

  void locked() {
    const auto now = b.now_us;
    CHECK(!b.support.active && b.runtime.halted && !b.runtime.armed && !c.rx.bound);
    CHECK(c.confirmed == 1 && c.rx.accepted == 2 && !c.busy);
    hn_identity fresh = id;
    ++fresh.generation;
    CHECK(!hn_board_arm(&b, true, now) && !hn_board_begin(&b, now) && !hn_board_boot(&b, fresh, now));
    hn_transmission tx{};
    for (unsigned l = 0; l < HN_LEGS; ++l) {
      CHECK(!hn_board_take(&b, port(l), false, now, &tx) && !tx.bus);
      CHECK(!hn_board_support_take(&b, port(l), now, &tx) && !tx.bus);
    }
  }

  // Poison outputs to catch stale frames in lanes that cannot dispatch.
  void protect(uint32_t now, unsigned expected, Packet (&p)[HN_AXES], const unsigned (&next)[HN_LEGS]) {
    hn_transmission tx[HN_LEGS]{};
    for (auto &item : tx) {
      item.bus = "old";
      item.bytes[0] = 0xfe;
      item.ticket.seq = 44;
    }
    CHECK(hn_board_protect(&b, now, tx) == expected);
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      if (!(expected & bit(leg))) {
        CHECK(!tx[leg].bus && !tx[leg].ticket.seq);
        for (const auto v : tx[leg].bytes) CHECK(!v);
        continue;
      }
      const unsigned i = 3*leg+next[leg];
      CHECK(next[leg] < 3 && tx[leg].ticket.slot == i && tx[leg].ticket.mode == HN_MOTOR_BRAKE);
      CHECK(hn_same_identity(tx[leg].ticket.identity, id) && !tx[leg].ticket.seq);
      CHECK(tx[leg].bus && !p[i].tx.bus);
      p[i].tx = tx[leg];
    }
  }

  void record(std::ostream &out, std::string_view name, unsigned slot) const {
    const auto s = hn_board_partial(&b);
    out << "{\"board\":\"" << (id.board == HN_R7 ? "R7" : "PCBA") << "\",\"case\":\"" << name
        << "\",\"slot\":" << slot << ",\"stop\":" << c.stop << ",\"us\":" << b.now_us
        << ",\"requested_us\":" << s.requested_us << ",\"catch_requested\":" << s.catch_requested
        << ",\"affected\":" << s.affected << ",\"motor_errors\":" << s.motor_errors
        << ",\"brake_timeout\":" << s.brake_timeout << ",\"silent_legs\":" << +s.silent_legs
        << ",\"brake_valid\":" << s.brake_valid << ",\"brake_sent\":" << c.brake.sent
        << ",\"complete\":" << s.complete << ",\"accepted\":" << c.rx.accepted
        << ",\"confirmed\":" << c.confirmed << "}\n";
  }
};

// All times below are relative to the original FOC failure. The virtual
// driver polls every 5 us, even while a different UART is still draining.
void run(std::ostream &out, uint8_t board, unsigned slot, std::string_view name) {
  const bool motor_error = name == "motor_error";
  const bool whole_leg = name == "leg_loss" || name == "partial";
  const unsigned lost = whole_leg ? 7u << (3*(slot/3)) :
      (name == "slot_loss" || name == "late") ? bit(slot) : 0;
  Rig x(board);
  x.inject(slot, motor_error);
  x.locked();
  const uint32_t trip = x.b.now_us;
  Packet p[HN_AXES]{};
  unsigned next[HN_LEGS]{}, sent[HN_AXES]{};
  unsigned due[HN_LEGS] = {250, 250, 250, 250};
  unsigned valid = 0, failed = 0, timeout = 0;
  x.protect(trip+249, 0, p, next);
  for (uint32_t dt = 250; dt <= 1550; ++dt) {
    const uint32_t now = trip+dt;
    x.service(now);
    hn_board_watch(&x.b, now);
    if (name == "interlock" && dt == 251) {
      CHECK(x.c.brake.sent == 0x249);
      hn_board_interlock(&x.b, true, now);
      hn_board_interlock(&x.b, false, now);
      x.protect(now+250, 0, p, next);
      const auto s = hn_board_partial(&x.b);
      CHECK(x.b.runtime.inhibited && !s.complete && !s.brake_valid);
      CHECK(x.c.brake_cancelled == 0x249 && !x.c.brake_failed && !s.brake_timeout && !s.silent_legs);
      CHECK(s.catch_requested && s.requested_us == trip);
      x.locked();
      x.record(out, name, slot);
      return;
    }
    if (name == "leg_loss" && dt == 1293) {
      // DMA finished, but the third brake never produced a UART TC event.
      hn_board copy = x.b;
      CHECK(copy.uart[slot/3].phase == HN_UART_WAIT_TC);
      hn_board_watch(&copy, trip+1500);
      const auto state = hn_board_partial(&copy);
      CHECK(copy.brake_tc == (HN_ALL_AXES ^ bit(slot+2)) && !copy.uart[slot/3].de);
      CHECK(state.brake_timeout == lost && !state.silent_legs && state.complete);
    }
    if (name == "leg_loss" && dt == 1499) {
      // Preempt the final silent window 1 us before expiry. Releasing the
      // button must not promote a cancelled transfer into a third timeout.
      hn_board copy = x.b;
      hn_board_interlock(&copy, true, now);
      hn_board_interlock(&copy, false, now);
      hn_board_watch(&copy, now+HN_REPLY_US);
      const auto state = hn_board_partial(&copy);
      CHECK(copy.runtime.inhibited && copy.runtime.control.brake_cancelled == bit(slot+2));
      CHECK(state.brake_timeout == (3u << slot) && state.brake_valid == (HN_ALL_AXES ^ lost));
      CHECK(state.affected == state.brake_timeout && !state.silent_legs && !state.complete);
      CHECK(state.catch_requested && state.requested_us == trip);
      // A byte at expiry is late in either ISR order. It proves activity
      // without crediting the brake or hiding the missed deadline.
      for (const bool timer_first : {false, true}) {
        copy = x.b;
        if (timer_first) hn_board_watch(&copy, now+1);
        const Packet &last = p[slot+2];
        const auto result = hn_board_rx(&copy, x.port(slot/3), last.tx.ticket,
                                        now+1, last.rx, 1, false, false, now+1);
        CHECK(result == (timer_first ? HN_SERIAL_STALE : HN_SERIAL_TIMEOUT));
        const auto expired = hn_board_partial(&copy);
        CHECK(expired.brake_timeout == lost && expired.complete && !expired.silent_legs);
        CHECK(expired.brake_valid == (HN_ALL_AXES ^ lost) && copy.runtime.bus[slot/3].draining);
      }
    }
    for (unsigned i = 0; i < HN_AXES; ++i) {
      if (!sent[i]) continue;
      const unsigned age = dt-sent[i], leg = i/3;
      const bool partial = i == slot && name == "partial";
      const bool late = i == slot && name == "late";
      const bool error = i == slot && motor_error;
      const bool crc = i == slot && name == "crc";
      if (age == 40) x.irq(p[i], HN_UART_DMA_DONE, now);
      if (age == 43) {
        x.irq(p[i], HN_UART_TC, now);
        // The CRC case carries a real error bit in an untrustworthy frame.
        if (!(lost & bit(i)) || partial || late) x.deliver(p[i], error || crc);
      }
      if (age == 70 && partial)
        CHECK(hn_board_rx(&x.b, x.port(leg), p[i].tx.ticket, now, p[i].rx, 8, false, false, now)
              == HN_SERIAL_PARTIAL);
      if (i == slot && name == "recovered" && age == 95) {
        auto stale = p[i].tx.ticket;
        --stale.identity.mcu_boot;
        CHECK(hn_board_rx(&x.b, x.port(leg), stale, boot-1, p[i].rx, sizeof p[i].rx,
                          true, false, now) == HN_SERIAL_STALE);
      }
      if (age == 100 && !(lost & bit(i))) {
        if (crc) p[i].rx[7] ^= 1;
        if (error || crc) {
          CHECK(x.reply(p[i], now) == HN_SERIAL_FAULT);
          failed |= bit(i);
          CHECK(hn_board_flushed(&x.b, x.port(leg), now));
          due[leg] = dt+250;
        } else {
          CHECK(x.reply(p[i], now) == HN_SERIAL_COMPLETE);
          valid |= bit(i);
          due[leg] = dt+5;
        }
      }
      if (age == 250 && (lost & bit(i))) {
        failed |= bit(i);
        timeout |= bit(i);
        CHECK(hn_board_flushed(&x.b, x.port(leg), now));
        due[leg] = dt+250;
      }
      if (age == 255 && late) {
        CHECK(x.reply(p[i], now) == HN_SERIAL_STALE);
        due[leg] = dt+250;
      }
    }
    if (dt%5 == 0) {
      unsigned ready = 0;
      for (unsigned l = 0; l < HN_LEGS; ++l)
        if (next[l] < 3 && due[l] == dt) ready |= bit(l);
      x.protect(now, ready, p, next);
      for (unsigned l = 0; l < HN_LEGS; ++l)
        if (ready & bit(l)) sent[3*l+next[l]++] = dt;
    }
    const auto s = hn_board_partial(&x.b);
    CHECK(!x.b.support.active && !x.c.busy && !x.c.rx.bound);
    CHECK(s.catch_requested && s.requested_us == trip);
    CHECK(s.affected == (bit(slot) | failed));
    CHECK(s.motor_errors == (motor_error ? bit(slot) : 0u));
    CHECK(s.brake_valid == valid && s.brake_timeout == timeout);
    CHECK(s.silent_legs == ((name == "leg_loss" && timeout == lost) ? bit(slot/3) : 0u));
    CHECK(s.complete == ((valid | failed) == HN_ALL_AXES));
  }
  CHECK(x.c.brake.sent == HN_ALL_AXES && hn_board_partial(&x.b).complete);
  for (unsigned l = 0; l < HN_LEGS; ++l)
    if (l != slot/3) CHECK(sent[3*l+2] == 460);
  x.locked();
  x.record(out, name, slot);
}
} // namespace

int main(int argc, char **argv) try {
  CHECK(argc == 2);
  std::ofstream out(argv[1]);
  out.exceptions(std::ios::badbit | std::ios::failbit);
  unsigned count = 0;
  for (const auto board : {HN_PCBA, HN_R7}) {
    for (unsigned slot = 0; slot < HN_AXES; ++slot) {
      for (std::string_view name : {"motor_error", "slot_loss", "leg_loss", "partial",
                                    "recovered", "late", "crc", "interlock"}) {
        if ((name == "leg_loss" || name == "partial") && slot%3) continue;
        if (name == "interlock" && slot) continue;
        run(out, board, slot, name);
        ++count;
      }
    }
  }
  out.close();
  std::cout << "M31 partial SIM: " << count << " cases, 2 boards, 12 axes, 4 UARTs\n";
  return 0;
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
