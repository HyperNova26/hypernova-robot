// SPDX-License-Identifier: Apache-2.0
#include "hn_device/bench_rx.hpp"

#include <hn_receiver.h>
#include <stdexcept>

namespace hn_device {
namespace {
Bench bind_observer(const BenchBinding & b) {
  const auto id = b.identity;
  const auto profile = hn_device_protocol::profile(id.board);
  if (!b.simulation || !b.listen_only || !b.motor_output_isolated || b.output_enables ||
      !id.host_boot || !id.mcu_boot || !id.generation || !b.epoch || b.leg >= HN_LEGS ||
      !hn_device_protocol::valid_profile(profile) || id.config != profile.config)
    throw std::invalid_argument("invalid passive SIM binding");
  for (unsigned i = 0; i < HN_AXES; ++i)
    if (b.ports[i / 3] != profile.axes[i].bus) throw std::invalid_argument("board port map");
  const char * legs[] = {"FL", "FR", "RL", "RR"};
  return Bench(id.host_boot, id.board == HN_R7 ? "R7" : "PCBA", legs[b.leg], "SIM_MCU");
}
}  // namespace

BenchRx::BenchRx(const BenchBinding & b, std::uint64_t started_us)
: binding_(b), started_us_(started_us), last_us_(started_us), observer_(bind_observer(b)) {}

void BenchRx::disconnect() {
  closed_ = true;
  observer_.disconnect();
}

bool BenchRx::advance(std::uint64_t now) {
  if (now < last_us_) disconnect();
  last_us_ = now;
  return !closed_;
}

bool BenchRx::ingest(const CapturedFd & f, std::uint64_t now) {
  if (!advance(now) || f.epoch != binding_.epoch || f.captured_us <= started_us_ ||
      f.captured_us < last_capture_us_ || f.captured_us > now ||
      now - f.captured_us >= 1000 * Bench::sample_ms) {
    observer_.reject_envelope();
    return false;
  }
  if (f.error) disconnect();
  hn_message msg{};
  if (closed_ || !f.fd || f.extended || f.remote || f.dlc != 15 ||
      !hn_decode(&f.payload, &msg)) {
    observer_.reject_envelope();
    return false;
  }
  const auto id = binding_.identity;
  if (!hn_same_identity(msg.identity, id)) {
    // A positive report from another boot invalidates the old, still-fresh
    // measurements. An already superseded generation cannot close a new one.
    if (last_capture_us_ && msg.kind == HN_STATUS && msg.identity.board == id.board &&
        msg.identity.config == id.config && msg.identity.host_boot == id.host_boot &&
        msg.identity.generation >= id.generation) disconnect();
    observer_.reject_envelope();
    return false;
  }
  last_capture_us_ = f.captured_us;
  return observer_.ingest(f.payload, f.captured_us / 1000, now / 1000);
}

Bench::Fields BenchRx::snapshot(std::uint64_t now) {
  advance(now);
  auto result = observer_.snapshot(now / 1000);
  result["capture_epoch"] = std::to_string(binding_.epoch);
  result["capture_closed"] = closed_ ? "true" : "false";
  return result;
}
}  // namespace hn_device
