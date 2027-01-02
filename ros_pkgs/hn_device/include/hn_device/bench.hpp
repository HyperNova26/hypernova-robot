// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>

#include "hn_device_protocol/telemetry.hpp"

namespace hn_device {

// Single-leg receive path. No command, permission, or transport output API.
class Bench {
public:
  using Fields = std::map<std::string, std::string>;
  static constexpr std::uint32_t sample_ms = 120, link_ms = 300;
  static constexpr const char * firmware = "sim-if12-v1";

  Bench(std::uint32_t run_id, std::string board, std::string leg, std::string source);
  bool ingest(const hn_frame & frame, std::uint64_t captured_ms, std::uint64_t now_ms);
  bool matches(const std::string & fw, const std::string & leg, const std::string & source) const;
  void reject_envelope();
  void disconnect();
  Fields snapshot(std::uint64_t now_ms);

private:
  struct Observation {
    hn_device_protocol::Sample stamp{};  // IF-12 receipt at simulator capture, before ROS queuing.
    std::uint64_t rx_ms{};               // Time the observer actually received the envelope.
  };

  bool advance(std::uint64_t now);
  bool reject(const char * reason);
  bool fresh(const Observation & o, std::uint64_t now, std::uint32_t ttl) const;
  std::string state(const Observation & o, bool valid, std::uint64_t now) const;

  std::uint32_t run_;
  std::string board_, leg_, source_;
  unsigned part_{};
  hn_device_protocol::Profile profile_;
  hn_identity id_{};
  std::uint32_t latest_generation_{};
  std::optional<hn_device_protocol::Telemetry> session_;
  std::uint64_t clock_{}, last_capture_{}, rejected_{};
  bool lost_{}, estop_latched_{}, unexpected_activity_{};
  std::uint32_t device_faults_{};
  std::array<std::uint16_t, 3> axis_faults_{};
  std::string rejection_;
  Observation status_, imu_;
  std::array<Observation, 3> axes_{};
};

}  // namespace hn_device
