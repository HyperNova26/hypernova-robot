// SPDX-License-Identifier: Apache-2.0
// M29 memory-only FDCAN. Check all 11-bit IDs and exercise sticky failures.
#include "hn_fdcan.h"

#include <algorithm>
#include <array>
#include <iostream>
#include <stdexcept>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)
constexpr uint64_t now = 1000000;
using Report = std::array<hn_frame, 1 + HN_LEGS>;

hn_fdcan_packet packet(uint16_t id) {
  hn_fdcan_packet p{};
  p.frame.id = id;
  p.frame.len = HN_LEN;
  p.fd = true;
  p.dlc = HN_FDCAN_DLC;
  // Deliberately not an IF-12 message. Ingress must not rewrite the payload.
  for (unsigned i = 0; i < HN_LEN; ++i) p.frame.data[i] = uint8_t(id + i);
  return p;
}

bool equal(const hn_frame &a, const hn_frame &b) {
  return a.id == b.id && a.len == b.len && std::equal(a.data, a.data + HN_LEN, b.data);
}

Report report(hn_identity id, uint32_t seq) {
  Report frames{};
  hn_message m{};
  m.identity = id;
  m.seq = seq;
  m.kind = HN_STATUS;
  m.body.status.mcu_ms = now / 1000;
  CHECK(hn_encode(&m, frames.data()));
  m.kind = HN_FB;
  for (m.part = 0; m.part < HN_LEGS; ++m.part) {
    m.body.fb.mcu_ms = now / 1000 - 1;
    m.body.fb.valid = 7;
    CHECK(hn_encode(&m, &frames[1 + m.part]));
  }
  return frames;
}

void blocked(hn_fdcan &f, hn_fdcan_fault reason) {
  CHECK(f.fault == reason && !f.count && !f.stop_pending && !f.tx_pending);
  hn_fdcan_purge(&f);
  hn_fdcan_fail(&f, HN_FDCAN_BUS_OFF);
  CHECK(f.fault == reason);
  auto p = packet(0x120);
  CHECK(hn_fdcan_push(&f, &p, now + 100, now + 100) == HN_FDCAN_FAULT);
  CHECK(hn_fdcan_pop(&f, &p.frame, now + 100) == HN_FDCAN_FAULT && equal(p.frame, {}));
  Report out{};
  out.fill(packet(0x110).frame);
  CHECK(!hn_fdcan_deliver(&f, out.data(), now + 100));
  for (const auto &frame : out) CHECK(equal(frame, {}));
}

void filters() {
  for (uint16_t id = 0; id < 2048; ++id) {
    hn_fdcan f{};
    auto p = packet(id);
    const auto tx = p.frame;
    const auto expected = id == 0x080 ? HN_FDCAN_STOP : id == 0x081 ? HN_FDCAN_HANDOVER :
        (id == 0x100 || (id >= 0x120 && id <= 0x123)) ? HN_FDCAN_QUEUED : HN_FDCAN_FILTERED;
    CHECK(hn_fdcan_push(&f, &p, now - 3, now) == expected);
    p.frame.data[0] ^= 1;
    hn_frame got{};
    if (expected == HN_FDCAN_STOP || expected == HN_FDCAN_QUEUED) {
      CHECK(hn_fdcan_pop(&f, &got, now + 1) == expected && equal(got, tx));
    }
    CHECK(hn_fdcan_pop(&f, &got, now + 2) == HN_FDCAN_EMPTY && equal(got, {}));
  }
  for (unsigned i = 0; i < 7; ++i) {
    hn_fdcan f{};
    auto p = packet(0x080);
    switch (i) {
      case 0: p.extended = true; break;
      case 1: p.remote = true; break;
      case 2: p.fd = false; break;
      case 3: p.dlc = 14; break;
      case 4: p.dlc = 64; break;
      case 5: p.frame.len = 63; break;
      case 6: p.frame.id = 0x880; break;
    }
    CHECK(hn_fdcan_push(&f, &p, now, now) == HN_FDCAN_FAULT);
    blocked(f, HN_FDCAN_FORMAT);
  }
}

void queues(hn_identity id) {
  hn_fdcan f{};
  hn_frame got{};
  auto cmd = packet(0x120);
  for (unsigned i = 0; i < 12; ++i) {
    if (i >= HN_FDCAN_DEPTH) {
      CHECK(hn_fdcan_pop(&f, &got, now) == HN_FDCAN_QUEUED);
      CHECK(got.data[0] == i - HN_FDCAN_DEPTH);
    }
    cmd.frame.data[0] = uint8_t(i);
    CHECK(hn_fdcan_push(&f, &cmd, now, now) == HN_FDCAN_QUEUED);
  }
  const auto frames = report(id, 1);
  CHECK(f.count == HN_FDCAN_DEPTH && hn_fdcan_stage(&f, frames.data(), now));
  for (auto reason : {HN_FDCAN_LOSS, HN_FDCAN_BUS_OFF, HN_FDCAN_OVERFLOW}) {
    auto failed = f;
    if (reason == HN_FDCAN_OVERFLOW)
      CHECK(hn_fdcan_push(&failed, &cmd, now, now) == HN_FDCAN_FAULT);
    else hn_fdcan_fail(&failed, reason);
    blocked(failed, reason);
  }
  auto stop = packet(0x080);
  auto handover = packet(0x081);
  CHECK(hn_fdcan_push(&f, &handover, now, now) == HN_FDCAN_HANDOVER);
  CHECK(f.count == HN_FDCAN_DEPTH && f.tx_pending);
  CHECK(hn_fdcan_push(&f, &stop, now, now) == HN_FDCAN_STOP);
  CHECK(!f.count && !f.tx_pending && f.stop_pending);
  CHECK(hn_fdcan_push(&f, &handover, now, now) == HN_FDCAN_FILTERED);
  CHECK(hn_fdcan_push(&f, &cmd, now, now) == HN_FDCAN_FILTERED);
  CHECK(!hn_fdcan_stage(&f, frames.data(), now));
  CHECK(hn_fdcan_pop(&f, &got, now) == HN_FDCAN_STOP && equal(got, stop.frame));
  CHECK(hn_fdcan_pop(&f, &got, now) == HN_FDCAN_EMPTY && equal(got, {}));
  Report out{};
  CHECK(!hn_fdcan_deliver(&f, out.data(), now));
  CHECK(hn_fdcan_push(&f, &cmd, now + 1, now + 2) == HN_FDCAN_QUEUED);
  auto delayed = f;
  CHECK(hn_fdcan_push(&delayed, &cmd, now, now + 2) == HN_FDCAN_FAULT);
  blocked(delayed, HN_FDCAN_CLOCK);
  auto future = f;
  CHECK(hn_fdcan_push(&future, &cmd, now + 3, now + 2) == HN_FDCAN_FAULT);
  blocked(future, HN_FDCAN_CLOCK);
  auto reversed = f;
  CHECK(hn_fdcan_pop(&reversed, &got, now + 1) == HN_FDCAN_FAULT);
  blocked(reversed, HN_FDCAN_CLOCK);
  hn_fdcan_purge(&f);
  CHECK(hn_fdcan_push(&f, &cmd, now + 1, now + 3) == HN_FDCAN_FAULT);
  blocked(f, HN_FDCAN_CLOCK);
}

void snapshots(hn_identity id) {
  hn_fdcan f{};
  const auto first = report(id, 1);
  CHECK(hn_fdcan_stage(&f, first.data(), now));
  auto second = report(id, 2);
  const auto expected = second;
  CHECK(hn_fdcan_stage(&f, second.data(), now + 10));
  second[1].data[2] ^= 1;
  Report got{};
  CHECK(hn_fdcan_deliver(&f, got.data(), now + 20));
  for (size_t i = 0; i < got.size(); ++i) CHECK(equal(got[i], expected[i]));
  CHECK(!hn_fdcan_deliver(&f, got.data(), now + 21));
  for (const auto &frame : got) CHECK(equal(frame, {}));
  for (unsigned i = 0; i < 7; ++i) {
    hn_fdcan bad{};
    CHECK(hn_fdcan_stage(&bad, first.data(), now));
    auto broken = expected;
    hn_message part{};
    CHECK(hn_decode(&broken[2], &part));
    switch (i) {
      case 0: broken[3].data[45] ^= 1; break;
      case 1: broken[2] = broken[1]; break;
      case 2: broken[2] = first[2]; break;
      case 3: ++part.identity.mcu_boot; CHECK(hn_encode(&part, &broken[2])); break;
      case 4: --part.body.fb.mcu_ms; CHECK(hn_encode(&part, &broken[2])); break;
      case 5: broken[0] = broken[4]; break;
      case 6: bad.tx[4].data[12] ^= 1; break;
    }
    if (i == 6) CHECK(!hn_fdcan_deliver(&bad, got.data(), now));
    else CHECK(!hn_fdcan_stage(&bad, broken.data(), now));
    blocked(bad, HN_FDCAN_FORMAT);
  }
}
}  // namespace

int main() {
  filters();
  for (uint8_t board : {HN_PCBA, HN_R7}) {
    const hn_identity id{board, board == HN_PCBA ? HN_CONFIG_PCBA : HN_CONFIG_R7, 11, 22, 1};
    queues(id);
    snapshots(id);
  }
  std::cout << "M29 FDCAN SIM passed: 2048 identifiers, metadata, STOP priority, FIFO faults and snapshots\n";
}
