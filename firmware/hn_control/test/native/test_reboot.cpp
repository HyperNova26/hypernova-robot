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
      auto peer = m22::standing_motor(3 * leg + motor);
      uint8_t rx[HN_MOTOR_RX_LEN]{};
      CHECK(peer.exchange(tx[leg].bytes, HN_MOTOR_TX_LEN, rx, sizeof rx));
      CHECK(hn_control_reply(&c, leg, tx[leg].ticket, rx, sizeof rx, now + 100));
    }
    now += 110;
  }
  CHECK(c.confirmed == 1 && c.motion.answered == HN_ALL_AXES);
}

// Preserve a callback exactly as dispatched, including its local ticket.
// A reply on the GO wire alone does not carry a boot identifier.
struct Callback {
  hn_transmission tx{};
  uint8_t rx[HN_MOTOR_RX_LEN]{};
};

Callback dispatch(hn_control &c, hn_identity id, uint64_t now, bool brake) {
  CHECK(hn_control_bind(&c, id, now));
  for (const auto &f : encode(id, now, 830)) CHECK(hn_control_receive(&c, &f, now) == HN_OK);
  CHECK(hn_control_begin(&c, now));
  Callback result{};
  CHECK(hn_control_take(&c, 0, now, &result.tx));
  if (brake) {
    hn_control_set_interlock(&c, true, now);
    CHECK(hn_control_brake(&c, 0, now + HN_REPLY_US, &result.tx));
  }
  m22::VirtualMotor peer{0};
  CHECK(peer.exchange(result.tx.bytes, HN_MOTOR_TX_LEN, result.rx, sizeof result.rx));
  return result;
}

void stale_callback(uint8_t board, bool host_reboot, bool brake) {
  constexpr uint64_t now = 1000000;
  hn_identity id{board, board == HN_PCBA ? HN_CONFIG_PCBA : HN_CONFIG_R7, 11, 22, 1};
  hn_control c{};
  const auto stale = dispatch(c, id, now, brake);
  c = {};
  if (host_reboot) ++id.host_boot;
  else ++id.mcu_boot;
  const auto fresh = dispatch(c, id, now, brake);
  const auto sent = now + (brake ? HN_REPLY_US : 0);
  const auto &round = brake ? c.brake : c.motion;
  const auto expected = brake ? HN_INTERLOCK : HN_RUN;
  CHECK(stale.tx.ticket.seq == fresh.tx.ticket.seq && stale.tx.ticket.slot == fresh.tx.ticket.slot &&
        stale.tx.ticket.mode == fresh.tx.ticket.mode);
  auto reply = [](hn_control &target, const Callback &packet, uint64_t t) {
    return hn_control_reply(&target, 0, packet.tx.ticket, packet.rx, sizeof packet.rx, t);
  };
  CHECK(!reply(c, stale, sent + 90));
  CHECK(!round.answered && !c.last_us[0] && !c.brake_failed && c.stop == expected);
  // The old reply cannot prevent the actual callback deadline from expiring.
  auto missing = c;
  hn_control_tick(&missing, sent + HN_REPLY_US);
  if (brake) CHECK(missing.brake_failed == 1 && !missing.brake.answered);
  else CHECK(missing.stop == HN_NO_REPLY && !missing.motion.answered);
  CHECK(reply(c, fresh, sent + 100) && round.answered == 1);
  CHECK(!reply(c, stale, sent + 110));
  CHECK(c.stop == expected && !c.brake_failed && round.reply_us[0] == sent + 100);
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
  for (uint8_t board : {HN_PCBA, HN_R7}) {
    reboot(board);
    for (bool host : {false, true})
      for (bool brake : {false, true}) stale_callback(board, host, brake);
  }
  std::cout << "M26 SIM PCBA and R7: stale boot batch blocked, fresh authority confirmed all axes\n"
            << "M27.1 SIM: old host and MCU callbacks rejected in all 8 motion and brake cases\n";
}
