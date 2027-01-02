// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "hn_device/bench.hpp"

namespace hn_device {

// One instance per passive observer. A new MCU generation clears the current
// measurements, never the observer's latched evidence or first detection time.
class BenchDiagnostics {
public:
  void append(Bench::Fields & f) {
    f["bench_version"] = "1";
    f["observation"] = observation(f);
    f["motion_allowed"] = "false";
    f["restart_allowed"] = "false";
    f["body_support"] = "UNKNOWN";  // Three axis speeds cannot establish stance.

    // Bench latches before rejecting sequence or ACK conflicts. Derive from
    // those latches, not the latest frame. Order breaks ties in a single frame.
    std::string hazards;
    auto record = [&](bool present, const char * name) {
      if (!present) return;
      if (first_.empty()) {
        first_ = name;
        first_ms_ = f.at("ms");
      }
      if (!hazards.empty()) hazards += '|';
      hazards += name;
    };
    record(f.at("estop_latched") == "true", "ESTOP");
    record(f.at("unexpected_activity") == "true", "UNEXPECTED_ACTIVITY");
    record(f.at("faults_latched") != "0", "BOARD_FAULT");
    record(f.at("hip.fault_latched") != "0", "HIP_FAULT");
    record(f.at("thigh.fault_latched") != "0", "THIGH_FAULT");
    record(f.at("calf.fault_latched") != "0", "CALF_FAULT");
    f["hazards"] = hazards;
    f["first_hazard"] = first_;
    f["first_hazard_ms"] = first_ms_;
  }

private:
  static const char * observation(const Bench::Fields & f) {
    if (f.at("event") == "START") return "STARTING";
    if (f.at("link") == "WAITING") return "WAITING";
    if (f.at("link") == "LOST") return "NEED_GENERATION";
    // IMU and state of charge remain independent optional observations.
    bool invalid = false, missing = false;
    for (const char * key : {"status.state", "hip.state", "thigh.state", "calf.state"}) {
      const auto & state = f.at(key);
      if (state == "STALE") return "STALE";
      invalid |= state == "INVALID";
      missing |= state != "VALID";
    }
    if (invalid) return "INVALID";
    if (missing || f.at("estop").empty() || f.at("contactor").empty() || f.at("bus_volts").empty())
      return "UNMEASURED";
    return "OBSERVED";
  }

  std::string first_, first_ms_;
};

}  // namespace hn_device
