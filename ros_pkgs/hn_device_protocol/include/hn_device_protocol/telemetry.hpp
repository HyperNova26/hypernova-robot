// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <optional>

#include "hn_device_protocol/host.hpp"

namespace hn_device_protocol {

struct Sample {
  std::uint32_t seq{}, mcu_ms{};
  std::uint64_t received_ms{};
};

struct Joint {
  double position{}, velocity{}, effort{}, temperature{};
  std::uint16_t fault{};
  bool valid{};
};

struct Leg {
  Sample stamp{};
  std::array<Joint, 3> joints{};
};

struct Imu {
  Sample stamp{};
  std::array<double, 3> acceleration{}, angular_velocity{};
  bool valid{};
};

struct Status {
  Sample stamp{};
  std::uint32_t accepted{}, applied{}, faults{};
  std::uint8_t rejection{};
  std::optional<bool> estop, contactor, docked, charging;
  std::optional<double> bus_volts, battery_fraction;
};

struct Hazards {
  bool estop{}, ack_conflict{};
  std::uint32_t device_faults{};
  std::array<std::uint16_t, HN_AXES> joint_faults{};
  bool any() const;
};

// One immutable session. A different boot invalidates all cached observations.
// Feedback is leg-local so a single leg can be observed without inventing 9 axes.
class Telemetry {
public:
  Telemetry(const Profile & manifest, hn_identity identity);
  // Returns whether a sample advanced. Even a rejected sample may latch a
  // newly observed hazard. Only a new session starts with empty latches.
  bool ingest(const hn_frame & frame, std::uint64_t now_ms);
  bool fresh(const Sample & sample, std::uint64_t now_ms, std::uint32_t limit_ms) const;
  bool complete(std::uint64_t now_ms, std::uint32_t limit_ms) const;
  // Unseen legs do not count as explicit invalid observations.
  std::optional<unsigned> invalid_axis() const;
  std::optional<Beacon> beacon() const;

  const std::array<Leg, HN_LEGS> & legs() const { return legs_; }
  const Status & status() const { return status_; }
  const Imu & imu() const { return imu_; }
  const Hazards & hazards() const { return hazards_; }

private:
  hn_identity identity_;
  bool bound_;
  std::uint64_t last_rx_ms_{};
  Sample anchor_{};
  Hazards hazards_{};
  std::array<Leg, HN_LEGS> legs_{};
  std::array<std::uint32_t, HN_LEGS> withdrawn_{};
  Status status_{};
  Imu imu_{};
};

}  // namespace hn_device_protocol
