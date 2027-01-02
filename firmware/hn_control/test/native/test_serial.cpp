// SPDX-License-Identifier: Apache-2.0
// Memory-only byte assembly tests. GO content checks belong to hn_control_reply.
#include "hn_serial.h"

#include <algorithm>
#include <array>
#include <iostream>
#include <stdexcept>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)
constexpr uint64_t start = 1000000;
constexpr std::array<uint8_t, HN_MOTOR_RX_LEN> frame{
    0xfd, 0xee, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
constexpr hn_ticket first{{HN_PCBA, HN_CONFIG_PCBA, 11, 22, 1}, 3, 0, HN_MOTOR_FOC};

hn_serial open_bus(hn_ticket ticket = first) {
  hn_serial s{};
  const uint64_t t = start - HN_REPLY_US;
  CHECK(!hn_serial_start(&s, ticket, t) && !hn_serial_flushed(&s, t));
  CHECK(hn_serial_drain(&s, t) && !hn_serial_ready(&s, start));
  CHECK(hn_serial_flushed(&s, t) && !hn_serial_start(&s, ticket, start - 1));
  CHECK(hn_serial_ready(&s, start) && hn_serial_start(&s, ticket, start));
  CHECK(!hn_serial_ready(&s, start) && !hn_serial_start(&s, ticket, start));
  CHECK(!hn_serial_flushed(&s, start) && s.active && s.sent_us == start);
  return s;
}

hn_serial_result full(hn_serial &s, hn_ticket captured, uint64_t received, uint64_t now) {
  return hn_serial_rx(&s, captured, received, frame.data(), frame.size(), true, false, now);
}

void splits(hn_ticket ticket) {
  for (size_t part = 1; part < frame.size(); ++part) {
    auto s = open_bus(ticket);
    const uint64_t t = start + ((HN_MOTOR_TX_LEN + part) * 5 + 1) / 2;
    // A later dequeue may process both events in one scheduler tick.
    CHECK(hn_serial_tick(&s, start + 100) == HN_SERIAL_IDLE);
    CHECK(hn_serial_rx(&s, ticket, t, frame.data(), part, false, false, start + 100) ==
          HN_SERIAL_PARTIAL);
    CHECK(s.active && s.used == part && !hn_serial_ready(&s, start + 100));
    CHECK(hn_serial_rx(&s, ticket, start + HN_WIRE_US, frame.data() + part, frame.size() - part,
                       true, false, start + 100) == HN_SERIAL_COMPLETE);
    CHECK(!s.active && s.used == frame.size() && std::equal(frame.begin(), frame.end(), s.bytes));
    CHECK(hn_same_identity(s.ticket.identity, ticket.identity) && s.ticket.mode == ticket.mode &&
          s.ticket.slot == ticket.slot && s.ticket.seq == ticket.seq);
    CHECK(!hn_serial_ready(&s, start + 104) && hn_serial_ready(&s, start + 105));
    CHECK(full(s, ticket, start + 101, start + 101) == HN_SERIAL_FAULT);
    CHECK(!hn_serial_ready(&s, start + 1000));
  }
}

void drain() {
  auto s = open_bus();
  CHECK(hn_serial_rx(&s, first, start + 70, frame.data(), 8, false, false, start + 70) ==
        HN_SERIAL_PARTIAL);
  CHECK(hn_serial_drain(&s, start + 71) && !s.used && !s.active);
  CHECK(std::all_of(std::begin(s.bytes), std::end(s.bytes), [](auto b) { return !b; }));
  CHECK(!hn_serial_ready(&s, start + 10000));  // No implicit purge, even after a long wait.
  CHECK(hn_serial_flushed(&s, start + 75));
  CHECK(full(s, first, start + 100, start + 130) == HN_SERIAL_STALE);
  CHECK(!hn_serial_ready(&s, start + 379) && hn_serial_ready(&s, start + 380));
  auto brake = first;
  brake.mode = HN_MOTOR_BRAKE;
  brake.seq = 0;
  CHECK(hn_serial_start(&s, brake, start + 380));
  CHECK(full(s, first, start + 105, start + 470) == HN_SERIAL_STALE);
  CHECK(hn_serial_tick(&s, start + 629) == HN_SERIAL_IDLE && s.active);
  CHECK(hn_serial_tick(&s, start + 630) == HN_SERIAL_TIMEOUT && !s.active);
  CHECK(hn_serial_tick(&s, start + 630) == HN_SERIAL_IDLE);
  CHECK(!hn_serial_flushed(&s, start + 630) && !hn_serial_ready(&s, start + 1000));
  CHECK(hn_serial_drain(&s, start + 630) && hn_serial_flushed(&s, start + 630));
  ++brake.slot;
  CHECK(hn_serial_start(&s, brake, start + 880));
  CHECK(full(s, brake, start + 980, start + 980) == HN_SERIAL_COMPLETE);
}

void delayed_events() {
  for (unsigned i = 0; i < 6; ++i) {
    auto s = open_bus();
    auto old = first;
    switch (i) {
      case 0: ++old.identity.host_boot; break;
      case 1: ++old.identity.mcu_boot; break;
      case 2: ++old.identity.generation; break;
      case 3: --old.seq; break;
      case 4: ++old.slot; break;
      case 5: old.mode = HN_MOTOR_BRAKE; old.seq = 0; break;
    }
    const auto captured = i < 2 ? start + 90 : start - 1;
    CHECK(hn_serial_rx(&s, first, start + 70, frame.data(), 8, false, false, start + 70) ==
          HN_SERIAL_PARTIAL);
    CHECK(full(s, old, captured, start + 90) == HN_SERIAL_STALE);
    CHECK(s.active && s.used == 8 && s.received_us == start + 70);
    auto lost = s;
    CHECK(full(lost, old, captured, start + 250) == HN_SERIAL_TIMEOUT);
    if (i >= 2) {
      auto wrong = s;
      CHECK(full(wrong, old, start + 91, start + 91) == HN_SERIAL_FAULT);
    }
    CHECK(hn_serial_rx(&s, first, start + 100, frame.data() + 8, 8, true, false, start + 100) ==
          HN_SERIAL_COMPLETE);
    CHECK(std::equal(frame.begin(), frame.end(), s.bytes));
  }
}

void malformed() {
  for (unsigned i = 0; i < 8; ++i) {
    auto s = open_bus();
    auto bad = first;
    switch (i) {
      case 0: bad.identity.board = HN_R7; break;
      case 1: bad.identity.host_boot = 0; break;
      case 2: bad.identity.mcu_boot = 0; break;
      case 3: bad.identity.generation = 0; break;
      case 4: bad.slot = HN_AXES; break;
      case 5: bad.seq = 0; break;
      case 6: bad.mode = HN_MOTOR_BRAKE; break;
      case 7: bad.mode = 2; break;
    }
    CHECK(full(s, bad, start + 100, start + 100) == HN_SERIAL_FAULT);
    CHECK(hn_serial_drain(&s, start + 100) && hn_serial_flushed(&s, start + 100));
    CHECK(!hn_serial_start(&s, bad, start + 350));
  }
  auto check = [](const uint8_t *data, size_t n, bool last, bool error, int offset) {
    auto s = open_bus();
    CHECK(hn_serial_rx(&s, first, start + offset, data, n, last, error, start + 100) ==
          HN_SERIAL_FAULT);
    CHECK(!s.active && !s.used && !hn_serial_ready(&s, start + 1000));
  };
  check(nullptr, 16, true, false, 100);
  check(frame.data(), 0, false, false, 100);
  check(frame.data(), SIZE_MAX, true, false, 100);
  check(frame.data(), 15, true, false, 100);
  check(frame.data(), 16, false, false, 100);
  check(frame.data(), 16, true, true, 100);
  for (int offset : {-1, 82, 101}) check(frame.data(), 16, true, false, offset);
  check(frame.data(), 8, false, false, 62);
  for (auto offset : {69, 70, 89}) {
    auto s = open_bus();
    CHECK(hn_serial_rx(&s, first, start + 70, frame.data(), 8, false, false, start + 70) ==
          HN_SERIAL_PARTIAL);
    CHECK(hn_serial_rx(&s, first, start + offset, frame.data() + 8, 8, true, false, start + 100) ==
          HN_SERIAL_FAULT);
  }
  auto s = open_bus();
  s.used = UINT8_MAX;  // A corrupt DMA byte count cannot index beyond the local buffer.
  CHECK(full(s, first, start + 100, start + 100) == HN_SERIAL_FAULT && !s.active);
  s = open_bus();
  CHECK(hn_serial_tick(&s, start - 1) == HN_SERIAL_FAULT && !s.active);
  CHECK(!hn_serial_drain(&s, start - 1));
  s = open_bus();
  CHECK(full(s, first, start + 100, start + 250) == HN_SERIAL_TIMEOUT);
  s = open_bus();
  CHECK(full(s, first, start + 249, start + 249) == HN_SERIAL_COMPLETE);
  CHECK(hn_serial_tick(nullptr, start) == HN_SERIAL_FAULT);
}
}  // namespace

int main() {
  for (uint8_t board : {HN_PCBA, HN_R7}) {
    for (uint8_t slot = 0; slot < HN_AXES; ++slot) {
      const hn_identity id{board, board == HN_PCBA ? HN_CONFIG_PCBA : HN_CONFIG_R7, 11, 22, 1};
      splits({id, 1, slot, HN_MOTOR_FOC});
      splits({id, 0, slot, HN_MOTOR_BRAKE});
    }
  }
  drain();
  delayed_events();
  malformed();
  std::cout << "M28 SIM serial: 720 split replies, stale events, purge, errors and deadlines passed\n";
}
