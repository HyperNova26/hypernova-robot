// SPDX-License-Identifier: Apache-2.0
#include "hn_device/bench.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace hn_device {
namespace {
constexpr std::array<const char *, 4> legs{"FL", "FR", "RL", "RR"};
constexpr std::array<const char *, 3> joints{"hip", "thigh", "calf"};
constexpr double still_rad_s = 0.02;  // SIM observation only, never drive eligibility.
const char * flag(bool value) { return value ? "true" : "false"; }
}  // namespace

Bench::Bench(std::uint32_t run, std::string board, std::string leg, std::string source)
: run_(run), board_(std::move(board)), leg_(std::move(leg)), source_(std::move(source)),
  profile_(hn_device_protocol::profile(board_ == "PCBA" ? HN_PCBA : HN_R7)) {
  const auto it = std::find(legs.begin(), legs.end(), leg_);
  if (!run_ || (board_ != "PCBA" && board_ != "R7") || it == legs.end() ||
      (source_ != "SIM_MCU" && source_ != "MUJOCO") || !hn_device_protocol::valid_profile(profile_))
    throw std::invalid_argument("expected a SIM run, PCBA/R7, one leg and SIM_MCU/MUJOCO");
  part_ = static_cast<unsigned>(it - legs.begin());
}

bool Bench::matches(const std::string & fw, const std::string & leg, const std::string & source) const {
  return fw == firmware && leg_ == leg && source_ == source;
}

bool Bench::reject(const char * reason) {
  ++rejected_;
  rejection_ = reason;
  return false;
}

void Bench::reject_envelope() { reject("SOURCE"); }

void Bench::disconnect() {
  if (session_) lost_ = true;
}

bool Bench::fresh(const Observation & o, std::uint64_t now, std::uint32_t ttl) const {
  return session_ && now >= o.rx_ms && now - o.rx_ms < ttl &&
    session_->fresh(o.stamp, now, ttl);
}

bool Bench::advance(std::uint64_t now) {
  if (now < clock_) {
    if (session_) lost_ = true;
    return false;
  }
  clock_ = now;
  // Evaluate gaps before ingest, even if no timer happened to fire during a gap.
  if (session_ && !fresh(status_, now, link_ms)) lost_ = true;
  return true;
}

std::string Bench::state(const Observation & o, bool valid, std::uint64_t now) const {
  if (!o.stamp.seq) return "UNAVAILABLE";
  if (lost_ || !fresh(o, now, sample_ms)) return "STALE";
  return valid ? "VALID" : "INVALID";
}

bool Bench::ingest(const hn_frame & frame, std::uint64_t captured, std::uint64_t now) {
  if (!advance(now)) return reject("CLOCK");
  if (captured > now || now - captured >= sample_ms) return reject("CAPTURE_TIME");
  hn_message m{};
  if (!hn_decode(&frame, &m)) return reject("FRAME");
  if (m.kind != HN_STATUS && m.kind != HN_FB && m.kind != HN_IMU) return reject("DIRECTION");
  if (m.kind == HN_FB && m.part != part_) return reject("LEG");
  const auto & id = m.identity;
  if (id.board != profile_.board || id.config != profile_.config || id.host_boot != run_)
    return reject("IDENTITY");
  if (id.generation < latest_generation_) return reject("OLD_GENERATION");
  // Faults and unexpected command acknowledgments are evidence even if
  // sequence, capture order or ACK consistency prevents a snapshot update.
  if (m.kind == HN_STATUS) {
    const auto & s = m.body.status;
    estop_latched_ |= (s.valid & s.flags & HN_ESTOP) != 0;
    device_faults_ |= s.fault_bits;
    unexpected_activity_ |= s.accepted != 0 || s.applied != 0;
  } else if (m.kind == HN_FB) {
    for (unsigned i = 0; i < 3; ++i) axis_faults_[i] |= m.body.fb.axes[i].fault;
  }
  if (captured < last_capture_) return reject("CAPTURE_ORDER");
  latest_generation_ = id.generation;
  if (id.generation > id_.generation) {
    // A fresh status is the only way to begin a new observation generation.
    // No Jetson handshake or heartbeat is sent. Old observations never cross it.
    if (session_) lost_ = true;
    if (m.kind != HN_STATUS) return reject("NEED_STATUS");
    if (m.body.status.applied > m.body.status.accepted) return reject("ACK_CONFLICT");
    session_.emplace(profile_, id);
    id_ = id;
    lost_ = false;
    status_ = imu_ = {};
    axes_ = {};
  } else if (lost_ || id.mcu_boot != id_.mcu_boot) {
    lost_ = true;
    return reject("NEED_GENERATION");
  }

  // Anchor the MCU clock at capture, so sensor lag and DDS queue delay add up.
  if (!session_->ingest(frame, captured)) return reject("SEQUENCE_OR_TIME");
  last_capture_ = captured;
  if (m.kind == HN_STATUS) {
    status_ = {session_->status().stamp, now};
  } else if (m.kind == HN_FB) {
    const auto & leg = session_->legs()[part_];
    for (unsigned i = 0; i < 3; ++i)
      if (leg.joints[i].valid) axes_[i] = {leg.stamp, now};
  } else if (session_->imu().valid) {
    imu_ = {session_->imu().stamp, now};
  }
  return true;
}

Bench::Fields Bench::snapshot(std::uint64_t now) {
  advance(now);
  using std::to_string;
  Fields f{
    {"ms", to_string(now)}, {"board", board_}, {"leg", leg_}, {"source", source_},
    {"run_id", to_string(run_)}, {"generation", to_string(id_.generation)},
    {"config", to_string(profile_.config)}, {"mcu_boot", to_string(id_.mcu_boot)},
    {"firmware", firmware}, {"if12_version", to_string(HN_VERSION)},
    {"link", !session_ ? "WAITING" : lost_ ? "LOST" : "CONNECTED"},
    {"rejected", to_string(rejected_)}, {"last_rejection", rejection_},
    {"estop_latched", flag(estop_latched_)}, {"faults_latched", to_string(device_faults_)},
    {"unexpected_activity", flag(unexpected_activity_)}
  };
  auto describe = [&](const std::string & prefix, const Observation & o, bool valid) {
    const auto & s = o.stamp;
    f[prefix + ".seq"] = s.seq ? to_string(s.seq) : "";
    f[prefix + ".mcu_ms"] = s.seq ? to_string(s.mcu_ms) : "";
    f[prefix + ".rx_ms"] = s.seq ? to_string(o.rx_ms) : "";
    f[prefix + ".captured_ms"] = s.seq ? to_string(s.received_ms) : "";
    f[prefix + ".age_ms"] = s.seq && now >= s.received_ms ? to_string(now - s.received_ms) : "";
    const auto value = state(o, valid, now);
    f[prefix + ".state"] = value;
    return value == "VALID";
  };

  const bool live = describe("status", status_, true);
  const auto s = session_ ? session_->status() : hn_device_protocol::Status{};
  auto bit = [live](std::optional<bool> value) { return live && value ? flag(*value) : ""; };
  f["estop"] = bit(s.estop);
  f["contactor"] = bit(s.contactor);
  f["charging"] = bit(s.charging);
  f["docked"] = bit(s.docked);
  f["bus_volts"] = live && s.bus_volts ? to_string(*s.bus_volts) : "";
  f["battery_fraction"] = live && s.battery_fraction ? to_string(*s.battery_fraction) : "";
  f["faults"] = live ? to_string(s.faults) : "";
  f["accepted"] = live ? to_string(s.accepted) : "";
  f["applied"] = live ? to_string(s.applied) : "";
  f["mcu_rejection"] = live ? to_string(s.rejection) : "";

  const auto imu = session_ ? session_->imu() : hn_device_protocol::Imu{};
  const bool imu_valid = describe("imu", imu_, imu.valid);
  const auto leg = session_ ? session_->legs()[part_] : hn_device_protocol::Leg{};
  bool complete = live;
  bool moving = false;
  for (unsigned i = 0; i < 3; ++i) {
    const std::string dimension(1, "xyz"[i]);
    f["imu.accel_" + dimension] = imu_valid ? to_string(imu.acceleration[i]) : "";
    f["imu.gyro_" + dimension] = imu_valid ? to_string(imu.angular_velocity[i]) : "";
    const std::string key = joints[i];
    const auto & axis = profile_.axes[part_ * 3 + i];
    const auto & j = leg.joints[i];
    const bool valid = describe(key, axes_[i], j.valid && !j.fault);
    f[key + ".name"] = axis.name;
    f[key + ".bus"] = axis.bus;
    f[key + ".motor_id"] = to_string(axis.motor_id);
    f[key + ".position"] = valid ? to_string(j.position) : "";
    f[key + ".velocity"] = valid ? to_string(j.velocity) : "";
    f[key + ".effort"] = valid ? to_string(j.effort) : "";
    f[key + ".temperature"] = valid ? to_string(j.temperature) : "";
    f[key + ".fault"] = (valid || (f[key + ".state"] == "INVALID" && j.valid)) ?
      to_string(j.fault) : "";
    f[key + ".fault_latched"] = to_string(axis_faults_[i]);
    complete &= valid;
    moving |= valid && std::abs(j.velocity) > still_rad_s;
  }
  f["stop"] = !complete ? "UNKNOWN" : moving ? "MOVING" : "STOPPED";
  return f;
}

}  // namespace hn_device
