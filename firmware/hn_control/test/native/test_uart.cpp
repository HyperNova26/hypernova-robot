// SPDX-License-Identifier: Apache-2.0
// M29 SIM. Exercise virtual UART direction, descriptor identity and timing.
#include "hn_uart.h"

#include <array>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error( \
    std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #x); } while (0)
constexpr uint64_t start = 1000000;
constexpr hn_identity pcba{HN_PCBA, HN_CONFIG_PCBA, 11, 12, 1}, r7{HN_R7, HN_CONFIG_R7, 21, 22, 1};

void routes(hn_identity id, const std::array<hn_uart_id, HN_LEGS> &expected) {
  for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
    CHECK(hn_uart_route(id, leg) == expected[leg]);
    CHECK(hn_uart_leg(id, expected[leg]) == leg);
  }
  CHECK(hn_uart_route(id, HN_LEGS) == HN_UART_NONE && hn_uart_leg(id, HN_UART_NONE) == HN_LEGS);
  CHECK(hn_uart_leg(id, id.board == HN_R7 ? HN_USART2 : HN_USART1) == HN_LEGS);
  id.config ^= 1;
  CHECK(hn_uart_route(id, 0) == HN_UART_NONE && hn_uart_leg(id, HN_UART4) == HN_LEGS);
}

hn_transmission make(hn_identity id, unsigned slot, bool brake) {
  hn_transmission tx{};
  tx.ticket = {id, brake ? 0u : 5u, uint8_t(slot), uint8_t(brake ? HN_MOTOR_BRAKE : HN_MOTOR_FOC)};
  tx.bus = hn_lookup_axis(id.board, id.config, slot)->bus;
  tx.bytes[0] = 0xfe;
  tx.bytes[1] = 0xee;
  tx.bytes[2] = uint8_t((tx.ticket.mode << 4) | slot % 3);
  return tx;
}

void cleared(const hn_uart &u) {
  CHECK(u.phase == HN_UART_IDLE && !u.de && !u.tx.bus && !u.used && !u.tx.ticket.identity.generation);
  for (auto b : u.tx.bytes) CHECK(!b);
}

void phases(hn_transmission tx) {
  const hn_ticket token = tx.ticket;
  const auto bus = hn_uart_route(token.identity, token.slot / 3);
  const auto other = hn_uart_route(token.identity, (token.slot / 3 + 1) % HN_LEGS);
  hn_uart u{};
  CHECK(!hn_uart_start(&u, other, &tx, start));
  CHECK(!hn_uart_start(&u, bus, &tx, UINT64_MAX));
  auto bad = tx;
  bad.bus = "wrong";
  CHECK(!hn_uart_start(&u, bus, &bad, start));
  bad = tx;
  bad.bytes[2] ^= 1;
  CHECK(!hn_uart_start(&u, bus, &bad, start));
  cleared(u);
  char label[16]{};
  std::strcpy(label, tx.bus);
  tx.bus = label;
  CHECK(hn_uart_start(&u, bus, &tx, start) && !hn_uart_start(&u, bus, &tx, start));
  label[0] = 'X';
  tx.bytes[0] = 0;
  tx.ticket.identity.host_boot = 0;
  CHECK(u.tx.bytes[0] == 0xfe && u.tx.bus[0] == 'U' && hn_same_identity(u.tx.ticket.identity, token.identity));
  CHECK(u.phase == HN_UART_TX && u.de && u.id == bus);
  auto old = token;
  ++old.identity.mcu_boot;
  CHECK(hn_uart_event(&u, bus, old, HN_UART_TC, start + 43) == HN_UART_STALE);
  CHECK(u.phase == HN_UART_TX && u.de);
  CHECK(hn_uart_event(&u, bus, token, HN_UART_DMA_DONE, start + 40) == HN_UART_OK);
  CHECK(u.phase == HN_UART_WAIT_TC && u.de);
  CHECK(hn_uart_event(&u, bus, token, HN_UART_TC, start + 43) == HN_UART_OK);
  CHECK(u.phase == HN_UART_RX && !u.de);
  for (unsigned n = 1; n <= 16; ++n) {
    auto partial = u;
    CHECK(hn_uart_chunk(&partial, bus, token, n, start + 43 + n * 5 / 2) == HN_UART_OK);
    CHECK(hn_uart_chunk(&partial, bus, old, 16, start + 83) == HN_UART_STALE && partial.used == n);
    if (n < 16) CHECK(hn_uart_chunk(&partial, bus, token, 16 - n, start + 83) == HN_UART_OK);
    CHECK(partial.used == 16 && !partial.de);
    CHECK(hn_uart_chunk(&partial, bus, token, 1, start + 100) == HN_UART_FAULT);
    cleared(partial);
  }
  hn_uart_cancel(&u);
  CHECK(hn_uart_event(&u, bus, token, HN_UART_DMA_DONE, start + 150) == HN_UART_STALE);
  cleared(u);
}

void interrupts() {
  const auto tx = make(r7, 0, false);
  const hn_ticket token = tx.ticket;
  const auto bus = HN_UART4;
  hn_uart active{};
  CHECK(hn_uart_start(&active, bus, &tx, start));
  auto reject = [&](hn_uart_irq irq, unsigned at, hn_uart_id port = HN_UART4) {
    auto copy = active;
    CHECK(hn_uart_event(&copy, port, token, irq, start + at) == HN_UART_FAULT);
    cleared(copy);
  };
  reject(HN_UART_TC, 43);
  reject(HN_UART_DMA_DONE, 39);
  reject(HN_UART_DMA_DONE, 40, HN_USART3);
  reject(HN_UART_ERROR, 17);
  for (unsigned i = 0; i < 3; ++i) {
    auto old = token;
    if (i == 0) ++old.identity.generation;
    if (i == 1) --old.seq;
    if (i == 2) ++old.slot;
    auto copy = active;
    CHECK(hn_uart_event(&copy, bus, old, HN_UART_DMA_DONE, start - 1) == HN_UART_STALE);
    CHECK(copy.de && copy.phase == HN_UART_TX);
    CHECK(hn_uart_event(&copy, bus, old, HN_UART_DMA_DONE, start + 40) == HN_UART_FAULT);
    cleared(copy);
  }
  CHECK(hn_uart_event(&active, bus, token, HN_UART_DMA_DONE, start + 40) == HN_UART_OK);
  reject(HN_UART_DMA_DONE, 41);
  reject(HN_UART_TC, 42);
  reject(HN_UART_TC, 250);
  auto premature = active;
  CHECK(hn_uart_chunk(&premature, bus, token, 16, start + 100) == HN_UART_FAULT);
  cleared(premature);
  // A delayed TC shifts the earliest possible RX completion, even if the
  // unshifted 83 us bound would otherwise suffice.
  CHECK(hn_uart_event(&active, bus, token, HN_UART_TC, start + 60) == HN_UART_OK);
  reject(HN_UART_TC, 62);
  for (auto us : {59, 99, 250}) {
    auto invalid = active;
    CHECK(hn_uart_chunk(&invalid, bus, token, 16, start + us) == HN_UART_FAULT);
    cleared(invalid);
  }
  CHECK(hn_uart_chunk(&active, bus, token, 8, start + 80) == HN_UART_OK);
  auto too_many = active;
  CHECK(hn_uart_chunk(&too_many, bus, token, SIZE_MAX, start + 100) == HN_UART_FAULT);
  auto old = token;
  ++old.identity.host_boot;
  CHECK(hn_uart_event(&active, bus, old, HN_UART_ERROR, start + 90) == HN_UART_STALE);
  CHECK(active.used == 8 && active.phase == HN_UART_RX);
  CHECK(hn_uart_chunk(&active, bus, token, 8, start + 100) == HN_UART_OK);
}
}  // namespace

int main() {
  routes(pcba, {HN_USART2, HN_USART3, HN_UART4, HN_UART5});
  routes(r7, {HN_UART4, HN_USART1, HN_USART3, HN_UART5});
  for (auto board : {pcba, r7})
    for (unsigned slot = 0; slot < HN_AXES; ++slot)
      for (bool brake : {false, true}) phases(make(board, slot, brake));
  interrupts();
  std::cout << "M29 UART SIM: 48 descriptors, 768 RX layouts, DMA/TC ordering, stale and fault checks passed\n";
}
