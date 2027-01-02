// SPDX-License-Identifier: Apache-2.0
#include "hn_motion_guard/model.hpp"

#include <cmath>

namespace hn_motion_guard {
namespace {
using S = Source;
constexpr std::array<const char *, count> names{
  "CLOCK", "DEVICE", "LOCOMOTION", "LOCALIZATION", "LIDAR_POSE",
  "BODY_TF", "POSE_PAIR", "ODOM", "SCAN", "BATTERY"};
constexpr Time lifetime(S s) {
  return s == S::Odom ? 200 * ms : (s == S::Battery ? 3000 * ms : 300 * ms);
}
// /clock and sensor topics may arrive one or two policy ticks out of order.
constexpr Time future_slack = 50 * ms;
}  // namespace

const char * name(Source s) { return names[index(s)]; }

const char * label(Quality q) {
  switch (q) {
    case Quality::Missing: return "MISSING";
    case Quality::Current: return "CURRENT";
    case Quality::Stale: return "STALE";
    case Quality::Invalid: return "INVALID";
  }
  return "INVALID";
}

void Inputs::clock(Time stamp, Time now) {
  const auto last = at(S::Clock);
  if (stamp < 0) {
    samples[index(S::Clock)].valid = false;
    stationary_since = -1;
    return;
  }
  if (stamp == last.stamp) return;  // Paused SIM can keep publishing the same tick.
  if (last.stamp > stamp || (last.received >= 0 && now - last.received >= lifetime(S::Clock))) {
    // /tf_static is published once. Never discard a latched E-stop on a clock reset.
    samples = {};
    stationary_since = -1;
    epoch_start = -1;
    clock_rewound = last.stamp > stamp;
  }
  if (epoch_start < 0) epoch_start = stamp;
  samples[index(S::Clock)] = {stamp, now, true};
}

bool Inputs::record(Source s, Time stamp, Time now, bool valid) {
  auto & sample = samples[index(s)];
  const auto clock_time = at(S::Clock).stamp;
  if (clock_time < 0) return false;
  if (stamp < epoch_start || stamp < sample.stamp || stamp - clock_time > future_slack) {
    sample.valid = false;
    return false;
  }
  if (stamp == sample.stamp) {
    // A repeated heartbeat can report a new fault, but cannot renew a measurement.
    if (!valid) sample.valid = false;
    return false;
  }
  sample = {stamp, now, valid};
  return true;
}

bool Inputs::odometry(Time stamp, Time now, bool valid, double vx, double vy, double wz) {
  const auto last = at(S::Odom);
  valid = valid && std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz);
  const bool stationary = valid && std::hypot(vx, vy) < 0.02 && std::abs(wz) < 0.05;
  const bool accepted = record(S::Odom, stamp, now, valid);
  if (!stationary || !at(S::Odom).valid) stationary_since = -1;
  if (accepted && stationary &&
      (stationary_since < 0 || stamp - last.stamp >= lifetime(S::Odom) ||
       now - last.received >= lifetime(S::Odom))) {
    stationary_since = stamp;
  }
  return accepted;
}

Quality Inputs::quality(S s, Time now) const {
  const auto & sample = at(s);
  if (sample.received < 0) return Quality::Missing;
  if (!sample.valid || now < sample.received) return Quality::Invalid;
  if (now - sample.received >= lifetime(s) || at(S::Clock).stamp - sample.stamp >= lifetime(s))
    return Quality::Stale;
  if (s != S::Clock && quality(S::Clock, now) != Quality::Current) return Quality::Stale;
  return Quality::Current;
}

Decision evaluate(const Decision & previous, const Inputs & in, Time now) {
  Decision out;
  out.stop_confirmed = in.quality(S::Odom, now) == Quality::Current &&
    in.stationary_since >= 0 && in.at(S::Odom).stamp - in.stationary_since >= 500 * ms;
  out.estop_latched = in.estop || previous.estop_latched;
  if (out.estop_latched) out.reason = "ESTOP";
  for (std::size_t i = 0; i < count && out.reason.empty(); ++i) {
    const auto s = static_cast<S>(i);
    const auto q = in.quality(s, now);
    if (s == S::PosePair && q == Quality::Invalid) {
      out.reason = "LOCALIZATION_MISMATCH";
    } else if (q != Quality::Current) {
      out.reason = std::string(name(s)) + "_" + label(q);
    } else if (s == S::Clock && in.at(s).stamp == in.epoch_start) {
      out.reason = in.clock_rewound ? "CLOCK_REWOUND" : "CLOCK_STARTING";
    } else if (s == S::Device && !in.link_connected) {
      out.reason = "MCU_DISCONNECTED";
    } else if (s == S::Device && !in.device_ok) {
      out.reason = "DEVICE_FAULT";
    } else if (s == S::Locomotion && !in.locomotion_ok) {
      out.reason = "LOCOMOTION_UNSAFE";
    } else if (s == S::Localization && !in.tracking) {
      out.reason = "LOCALIZATION_LOST";
    } else if (s == S::BodyTF && !in.map_transform) {
      out.reason = "MAP_TF_MISSING";
    } else if (s == S::Locomotion && in.at(s).stamp == in.epoch_start) {
      out.reason = "LOCOMOTION_STARTING";
    }
  }
  const bool healthy = out.reason.empty();
  // Recovery is advisory. Only a future authenticated session may release a hold.
  out.held = previous.held || out.estop_latched || (previous.auto_eligible && !healthy);
  out.auto_eligible = out.teleop_eligible = healthy && !out.held;
  out.resume_eligible = healthy && out.held && out.stop_confirmed;
  if (healthy) out.reason = out.held ? "HELD" : "READY";
  return out;
}

}  // namespace hn_motion_guard
