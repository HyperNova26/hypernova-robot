// SPDX-License-Identifier: Apache-2.0
#include "hn_device_protocol/telemetry.hpp"

#include <hn_receiver.h>

namespace hn_device_protocol {

bool Hazards::any() const {
  if (estop || ack_conflict || device_faults) return true;
  for (auto fault : joint_faults) if (fault) return true;
  return false;
}

bool Telemetry::fresh(const Sample & sample, std::uint64_t now_ms, std::uint32_t limit_ms) const {
  if (!bound_ || !sample.seq || now_ms < last_rx_ms_ || now_ms < sample.received_ms ||
      now_ms - sample.received_ms >= limit_ms) return false;
  // The fastest observed MCU clock projection bounds the age of late arrivals.
  // Compare only elapsed times, with 64-bit arithmetic across the 32-bit tick limit.
  const auto elapsed = now_ms - anchor_.received_ms;
  const auto until = std::uint64_t(sample.mcu_ms) + limit_ms;
  return until > anchor_.mcu_ms && elapsed < until - anchor_.mcu_ms;
}

Telemetry::Telemetry(const Profile & manifest, hn_identity identity)
: identity_(identity),
  bound_(valid_profile(manifest) && identity.board == manifest.board &&
         identity.config == manifest.config && identity.host_boot &&
         identity.mcu_boot && identity.generation) {}

bool Telemetry::ingest(const hn_frame & frame, std::uint64_t now_ms) {
  hn_message msg{};
  if (!bound_ || !hn_decode(&frame, &msg)) return false;
  if (now_ms < last_rx_ms_ || msg.identity.mcu_boot != identity_.mcu_boot ||
      msg.identity.host_boot != identity_.host_boot) {
    bound_ = false;
    legs_ = {};
    status_ = {};
    imu_ = {};
    return false;
  }
  if (!hn_same_identity(identity_, msg.identity)) return false;
  auto advance = [&](Sample & sample, std::uint32_t mcu_ms) {
    if (msg.seq <= sample.seq || (sample.seq && mcu_ms <= sample.mcu_ms)) return false;
    sample = {msg.seq, mcu_ms, now_ms};
    if (!anchor_.seq || (mcu_ms > anchor_.mcu_ms &&
        mcu_ms - anchor_.mcu_ms > now_ms - anchor_.received_ms)) anchor_ = sample;
    last_rx_ms_ = now_ms;
    return true;
  };
  if (msg.kind == HN_STATUS) {
    const auto & s = msg.body.status;
    if ((s.valid & s.flags & HN_ESTOP) != 0) hazards_.estop = true;
    hazards_.device_faults |= s.fault_bits;
    if (msg.seq <= status_.stamp.seq) return false;
    if (s.applied > s.accepted || s.accepted < status_.accepted || s.applied < status_.applied) {
      hazards_.ack_conflict = true;
      return false;
    }
    if (!advance(status_.stamp, s.mcu_ms)) return false;
    status_.accepted = s.accepted;
    status_.applied = s.applied;
    status_.faults = s.fault_bits;
    status_.rejection = s.rejection;
    auto signal = [&](unsigned bit) -> std::optional<bool> {
      if (!(s.valid & bit)) return std::nullopt;
      return (s.flags & bit) != 0;
    };
    status_.estop = signal(HN_ESTOP);
    status_.contactor = signal(HN_CONTACTOR);
    status_.docked = signal(HN_DOCKED);
    status_.charging = signal(HN_CHARGING);
    status_.bus_volts = s.valid & HN_VMOT ? std::optional<double>(s.bus_mv / 1000.) : std::nullopt;
    status_.battery_fraction = s.valid & HN_BATTERY ?
      std::optional<double>(s.battery_permille / 1000.) : std::nullopt;
    return true;
  }
  if (msg.kind == HN_FB) {
    const auto & fb = msg.body.fb;
    auto & leg = legs_[msg.part];
    for (unsigned i = 0; i < 3; ++i)
      hazards_.joint_faults[msg.part * 3 + i] |= fb.axes[i].fault;
    // A CUT or fault can withdraw validity in the measurement's own MCU tick.
    // Only clear bits. A frozen clock cannot refresh or restore a measurement.
    if (msg.seq <= withdrawn_[msg.part]) return false;
    if (leg.stamp.seq && msg.seq > leg.stamp.seq && fb.mcu_ms == leg.stamp.mcu_ms) {
      if (fb.valid != 7) withdrawn_[msg.part] = msg.seq;
      for (unsigned i = 0; i < 3; ++i)
        if (!(fb.valid & (1u << i))) leg.joints[i].valid = false;
      return false;
    }
    if (!advance(leg.stamp, fb.mcu_ms)) return false;
    for (unsigned i = 0; i < 3; ++i) {
      const auto & a = fb.axes[i];
      leg.joints[i] = {a.q_mrad / 1000., a.dq_mrad_s / 1000., a.tau_mNm / 1000.,
                       a.temp_deci_c / 10., a.fault, (fb.valid & (1u << i)) != 0};
    }
    return true;
  }
  if (msg.kind == HN_IMU) {
    const auto & imu = msg.body.imu;
    if (!advance(imu_.stamp, imu.mcu_ms)) return false;
    for (unsigned i = 0; i < 3; ++i) {
      imu_.acceleration[i] = imu.values[i] / 100.;
      imu_.angular_velocity[i] = imu.values[i + 3] / 1000.;
    }
    imu_.valid = imu.valid;
    return true;
  }
  return false;
}

std::optional<Beacon> Telemetry::beacon() const {
  if (hazards_.any() || !fresh(status_.stamp, last_rx_ms_, max_beacon_age_ms + 1)) return std::nullopt;
  return Beacon{identity_, status_.stamp.mcu_ms, status_.stamp.received_ms};
}

std::optional<unsigned> Telemetry::invalid_axis() const {
  for (unsigned i = 0; i < HN_AXES; ++i) {
    const auto & leg = legs_[i / 3];
    if (leg.stamp.seq && !leg.joints[i % 3].valid) return i;
  }
  return std::nullopt;
}

bool Telemetry::complete(std::uint64_t now_ms, std::uint32_t limit_ms) const {
  if (hazards_.any()) return false;
  for (const auto & leg : legs_) {
    if (!fresh(leg.stamp, now_ms, limit_ms) || leg.stamp.seq != legs_[0].stamp.seq ||
        leg.stamp.mcu_ms != legs_[0].stamp.mcu_ms) return false;
    for (const auto & joint : leg.joints) {
      if (!joint.valid || joint.fault) return false;
    }
  }
  return true;
}

}  // namespace hn_device_protocol
