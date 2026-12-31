// SPDX-License-Identifier: Apache-2.0
// Offline cold boot: the boot ID changes, even if the clock and sequence repeat.
#include "hn_control.h"
#include "virtual_motor.hpp"

#include <array>
#include <iostream>
#include <stdexcept>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (0)
using Batch = std::array<hn_frame, HN_LEGS>;

Batch encode(hn_identity id, uint64_t now, int16_t thigh) {
  hn_target axes[HN_AXES]{};
  for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
    axes[3*leg] = {int16_t(leg % 2 ? -100 : 100), 0, 0, 2500, 500};
    axes[3*leg+1] = {thigh, 0, 0, 2500, 500};
    axes[3*leg+2] = {-1500, 0, 0, 2500, 500};
  }
  Batch frames{};
  hn_message m{};
  m.identity = id;
  m.kind = HN_CMD;
  m.mode = HN_ACTIVE;
  m.seq = 1;
  m.body.cmd.deadline_ms = now / 1000 + 38;
  m.body.cmd.group_crc = hn_group_crc(axes);
  for (m.part = 0; m.part < HN_LEGS; ++m.part) {
    for (unsigned j = 0; j < 3; ++j) m.body.cmd.axes[j] = axes[3*m.part+j];
    CHECK(hn_encode(&m, &frames[m.part]));
  }
  return frames;
}

void complete(hn_control &c, const Batch &frames, uint64_t now) {
  for (const auto &f : frames) CHECK(hn_control_receive(&c, &f, now) == HN_OK);
  CHECK(hn_control_begin(&c, now));
  for (uint8_t motor = 0; motor < 3; ++motor) {
    hn_transmission tx[HN_LEGS]{};
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) CHECK(hn_control_take(&c, leg, now, &tx[leg]));
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      m22::VirtualMotor peer{motor};
      uint8_t rx[HN_MOTOR_RX_LEN]{};
      CHECK(peer.exchange(tx[leg].bytes, HN_MOTOR_TX_LEN, rx, sizeof rx));
      CHECK(hn_control_reply(&c, leg, tx[leg].ticket, rx, sizeof rx, now + 100));
    }
    now += 110;
  }
  CHECK(c.confirmed == 1 && c.motion.answered == HN_ALL_AXES);
}

void reboot(uint8_t board) {
  constexpr uint64_t now = 1000000;
  hn_identity id{board, board == HN_PCBA ? HN_CONFIG_PCBA : HN_CONFIG_R7, 11, 22, 1};
  hn_control c{};
  CHECK(hn_control_bind(&c, id, now));
  const auto previous = encode(id, now, 830);
  complete(c, previous, now);

  // Lose volatile state. Supply a distinct simulated MCU boot ID while keeping
  // all other identity fields and the unexpired command's clock unchanged.
  c = {};
  ++id.mcu_boot;
  for (const auto &f : previous) CHECK(hn_control_receive(&c, &f, now) == HN_BLOCKED);
  CHECK(hn_control_bind(&c, id, now));
  for (unsigned i = 0; i < previous.size(); ++i) {
    CHECK(hn_control_receive(&c, &previous[i], now) == (i ? HN_BLOCKED : HN_SESSION));
    CHECK(!hn_control_begin(&c, now));
    hn_transmission tx{};
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) CHECK(!hn_control_take(&c, leg, now, &tx));
  }
  CHECK(c.stop == HN_LINK_FAULT && !c.rx.bound && !c.rx.ready && !c.rx.active);
  CHECK(!c.rx.accepted && !c.rx.applied && !c.motion.sent && !c.confirmed);
  for (const auto &f : encode(id, now, 810)) CHECK(hn_control_receive(&c, &f, now) == HN_BLOCKED);

  // Separate post-fault inspection with synthetic stationary evidence.
  hn_recovery proof{id, {}};
  const auto first = now + 20000;
  CHECK(hn_stop_begin(&proof.monitor, first, id.generation, true));
  hn_stop_sample sample{};
  sample.valid = sample.in_limits = true;
  sample.axes = HN_ALL_AXES;
  sample.feet = 15;
  for (unsigned k = 0; k < HN_STOP_SAMPLES; ++k) {
    sample.us = first + k * HN_STOP_STEP_US;
    hn_stop_observe(&proof.monitor, &sample, sample.us);
  }
  ++id.generation;
  CHECK(!hn_control_bind(&c, id, sample.us));
  CHECK(!hn_control_rearm(&c, id, sample.us, &proof, false));
  CHECK(hn_control_rearm(&c, id, sample.us, &proof, true));
  CHECK(!c.motion.sent && !c.rx.ready && !hn_control_begin(&c, sample.us));
  complete(c, encode(id, sample.us, 810), sample.us);
  CHECK(c.rx.output[1].q_mrad == 810);
}
}  // namespace

int main() {
  reboot(HN_PCBA);
  reboot(HN_R7);
  std::cout << "M26 SIM PCBA and R7: stale boot batch blocked, fresh authority confirmed all axes\n";
}
