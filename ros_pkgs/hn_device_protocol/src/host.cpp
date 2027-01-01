// SPDX-License-Identifier: Apache-2.0
#include "hn_device_protocol/host.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

#include <hn_mapping.h>
#include <hn_receiver.h>

namespace hn_device_protocol {
namespace {
constexpr std::uint64_t skew_ms = 2;
constexpr Scale wire_scale{1000, 1000, 1000, 100, 1000};
// ROS names are fixed in logical IF-12 order, independent of UART routing.
constexpr std::array axis_names{
  "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
  "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
  "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"};
static_assert(HN_AXES == axis_names.size());

Error deadline(const hn_identity & identity, const Timing & t,
               std::uint64_t & expiry, std::uint32_t & mcu_deadline) {
  if (t.ttl_ms == 0 || t.ttl_ms > HN_MAX_TTL_MS || t.source_ms > t.now_ms ||
      t.source_ms > std::numeric_limits<std::uint64_t>::max() - t.ttl_ms)
    return Error::Time;
  expiry = t.source_ms + t.ttl_ms;
  if (expiry <= t.now_ms || expiry - t.now_ms <= skew_ms) return Error::Time;
  const auto & b = t.beacon;
  if (!hn_same_identity(identity, b.identity) || b.received_ms > t.now_ms ||
      t.now_ms - b.received_ms > max_beacon_age_ms)
    return Error::Beacon;

  // The receive timestamp is a conservative anchor for the MCU tick in STATUS.
  // Compute the bounded host delta first, with no cross-clock subtraction.
  const auto delta = expiry - b.received_ms - skew_ms;
  if (delta > std::numeric_limits<std::uint32_t>::max() - b.mcu_ms) return Error::Time;
  mcu_deadline = b.mcu_ms + static_cast<std::uint32_t>(delta);
  return Error::Ok;
}

template<class Integer>
bool quantize(float value, std::uint16_t scale, Integer & out) {
  // Check the interval in the source's float32 domain before rounding. This
  // rejects tiny negative gains as well as overflows that would round back in.
  if (!std::isfinite(value) ||
      value < static_cast<float>(std::numeric_limits<Integer>::lowest()) / scale ||
      value > static_cast<float>(std::numeric_limits<Integer>::max()) / scale)
    return false;
  out = static_cast<Integer>(std::round(static_cast<double>(value) * scale));
  return true;
}

bool shape(const hn_interfaces::msg::JointTargets & t, std::size_t size) {
  return t.name.size() == size && t.position.size() == size && t.velocity.size() == size &&
    t.effort.size() == size && t.kp.size() == size && t.kd.size() == size;
}

Error targets(const Profile & p, const hn_interfaces::msg::JointTargets & t,
              std::array<hn_target, HN_AXES> & result) {
  if (!shape(t, HN_AXES)) return Error::Shape;
  std::array<bool, HN_AXES> seen{};
  for (std::size_t i = 0; i < t.name.size(); ++i) {
    const auto axis = std::find_if(p.axes.begin(), p.axes.end(),
      [&](const Axis & a) { return a.name == t.name[i]; });
    if (axis == p.axes.end()) return Error::Name;
    const auto slot = static_cast<std::size_t>(axis - p.axes.begin());
    if (seen[slot]) return Error::Name;
    seen[slot] = true;
    auto & v = result[slot];
    if (!quantize(t.position[i], p.scale.position, v.q_mrad) ||
        !quantize(t.velocity[i], p.scale.velocity, v.dq_mrad_s) ||
        !quantize(t.effort[i], p.scale.effort, v.tau_mNm) ||
        !quantize(t.kp[i], p.scale.kp, v.kp_centi) ||
        !quantize(t.kd[i], p.scale.kd, v.kd_milli))
      return Error::Value;
  }
  return Error::Ok;
}
}  // namespace

Profile profile(std::uint8_t board) {
  Profile p;
  p.config = hn_board_config(board);
  if (!p.config) return {};
  p.board = board;
  p.units = HN_UNITS;
  p.scale = wire_scale;
  for (std::size_t i = 0; i < p.axes.size(); ++i) {
    const auto * a = hn_lookup_axis(board, p.config, i);
    if (!a || !a->bus) return {};
    p.axes[i] = {axis_names[i], a->bus, a->motor_id, a->direction, a->zero_mrad, a->gear_centi};
  }
  return p;
}

bool valid_profile(const Profile & p) {
  const auto & s = p.scale;
  if (!p.config || p.config != hn_board_config(p.board) || p.units != HN_UNITS ||
      s.position != wire_scale.position || s.velocity != wire_scale.velocity ||
      s.effort != wire_scale.effort || s.kp != wire_scale.kp || s.kd != wire_scale.kd)
    return false;
  // Matching every slot also excludes duplicate names and (bus, motor ID) pairs.
  for (std::size_t i = 0; i < p.axes.size(); ++i) {
    const auto & a = p.axes[i];
    const auto * b = hn_lookup_axis(p.board, p.config, i);
    if (!b || !b->bus || a.name != axis_names[i] || a.bus != b->bus ||
        a.motor_id != b->motor_id || a.direction != b->direction ||
        a.zero_mrad != b->zero_mrad || a.gear_centi != b->gear_centi) return false;
  }
  return true;
}

static Error validate_session(const Profile & p, const hn_identity & identity, std::uint32_t seq) {
  if (!valid_profile(p)) return Error::Profile;
  if (identity.board != p.board || identity.config != p.config || identity.host_boot == 0 ||
      identity.mcu_boot == 0 || identity.generation == 0 || seq == 0)
    return Error::Identity;
  return Error::Ok;
}

Error encode_handover(const Profile & p, const hn_identity & identity, std::uint32_t confirmed,
                      hn_frame & out) {
  out = {};
  const auto error = validate_session(p, identity, confirmed);
  if (error != Error::Ok) return error;
  hn_message message{};
  message.identity = identity;
  message.seq = confirmed;
  message.kind = HN_HANDOVER;
  return hn_encode(&message, &out) ? Error::Ok : Error::Encode;
}

Error encode_command(const Profile & p, const hn_identity & identity, std::uint32_t seq,
                     const Command & command, const Timing & timing, Batch & out) {
  out = {};
  const auto session = validate_session(p, identity, seq);
  if (session != Error::Ok) return session;

  hn_message message{};
  message.identity = identity;
  message.seq = seq;
  Batch batch;
  if (command.mode == Command::MODE_CUT) {
    // STOP is independent of the motion deadline and has no command payload.
    if (!shape(command.targets, 0)) return Error::Shape;
    message.kind = HN_STOP;
    if (!hn_encode(&message, &batch.frames[0])) return Error::Encode;
    batch.count = 1;
  } else if (command.mode == Command::MODE_ACTIVE) {
    auto error = deadline(identity, timing, batch.host_expiry_ms, batch.deadline_ms);
    if (error != Error::Ok) return error;
    std::array<hn_target, HN_AXES> axes{};
    error = targets(p, command.targets, axes);
    if (error != Error::Ok) return error;
    batch.source_ms = timing.source_ms;
    batch.created_ms = timing.now_ms;
    message.kind = HN_CMD;
    message.mode = HN_ACTIVE;
    message.body.cmd.deadline_ms = batch.deadline_ms;
    message.body.cmd.group_crc = hn_group_crc(axes.data());
    for (std::uint8_t part = 0; part < HN_LEGS; ++part) {
      message.part = part;
      constexpr auto per_leg = std::size(message.body.cmd.axes);
      static_assert(HN_AXES == HN_LEGS * per_leg);
      std::copy_n(axes.data() + part * per_leg, per_leg, message.body.cmd.axes);
      if (!hn_encode(&message, &batch.frames[part])) return Error::Encode;
    }
    batch.count = HN_LEGS;
  } else {
    return Error::Mode;
  }
  out = batch;
  return Error::Ok;
}

bool can_retry(const Batch & batch, const Timing & t) {
  if (batch.count != HN_LEGS || t.source_ms != batch.source_ms || t.now_ms < batch.created_ms)
    return false;
  hn_message original{};
  if (!hn_decode(&batch.frames[0], &original) || original.kind != HN_CMD ||
      batch.deadline_ms != original.body.cmd.deadline_ms)
    return false;
  std::uint64_t expiry;
  std::uint32_t limit;
  if (deadline(original.identity, t, expiry, limit) != Error::Ok ||
      expiry != batch.host_expiry_ms || batch.deadline_ms > limit)
    return false;
  const auto estimated_now = t.beacon.mcu_ms + (t.now_ms - t.beacon.received_ms);
  if (estimated_now >= batch.deadline_ms) return false;
  // Reuse the portable assembly rules on a temporary copy, without changing
  // any live sequence state. A damaged or mixed retry never leaves this layer.
  const auto now = static_cast<std::uint32_t>(estimated_now);
  hn_receiver check{};
  if (!hn_bind(&check, original.identity, now)) return false;
  for (const auto & frame : batch.frames) {
    if (hn_receive(&check, &frame, now) != HN_OK) return false;
  }
  return check.ready && check.accepted == original.seq;
}
}  // namespace hn_device_protocol
