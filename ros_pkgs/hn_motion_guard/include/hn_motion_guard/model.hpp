// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace hn_motion_guard {

// SIM timestamps and local steady receive times are separate nanosecond domains.
using Time = std::int64_t;
constexpr Time ms = 1'000'000;
enum class Source : std::size_t {
  Clock, Device, Locomotion, Localization, LidarPose, BodyTF, PosePair, Odom, Scan, Battery, Count
};
constexpr auto count = static_cast<std::size_t>(Source::Count);
constexpr auto index(Source s) { return static_cast<std::size_t>(s); }
enum class Quality { Missing, Current, Stale, Invalid };
const char * name(Source s);
const char * label(Quality q);

struct Sample {
  Time stamp = -1;
  Time received = -1;
  bool valid = false;
};

struct Inputs {
  std::array<Sample, count> samples{};
  Time epoch_start = -1;
  Time stationary_since = -1;
  bool estop = false;
  bool link_connected = false;
  bool device_ok = false;
  bool locomotion_ok = false;
  bool tracking = false;
  bool map_transform = false;
  bool clock_rewound = false;

  const Sample & at(Source s) const { return samples[index(s)]; }
  void clock(Time stamp, Time now);
  bool record(Source s, Time stamp, Time now, bool valid = true);
  bool odometry(Time stamp, Time now, bool valid, double vx, double vy, double wz);
  Quality quality(Source s, Time now) const;
};

struct Decision {
  std::string reason;
  bool auto_eligible = false;
  bool teleop_eligible = false;
  bool stop_confirmed = false;
  bool resume_eligible = false;
  bool held = false;
  bool estop_latched = false;
  // M1 has no authority, session or velocity source. Never forward this candidate.
  std::array<double, 3> velocity{};
};

Decision evaluate(const Decision & previous, const Inputs & in, Time now);

}  // namespace hn_motion_guard
