// SPDX-License-Identifier: Apache-2.0
#include "hn_device/authority.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace hn_device {
namespace {
// All deadlines are exclusive.
constexpr std::uint64_t app_ms = 1500, permit_ms = 300, candidate_ms = 200;
constexpr std::uint64_t health_ms = 120, output_ms = 80;

bool valid_twist(const geometry_msgs::msg::Twist & v) {
  return v.linear.z == 0.0 && v.angular.x == 0.0 && v.angular.y == 0.0 &&
    std::hypot(v.linear.x, v.linear.y) <= 1.0 && std::abs(v.angular.z) <= 1.5;
}
}  // namespace

Authority::Authority(std::uint32_t run_id) : run_id_(run_id) {}

void Authority::block(const std::string & reason) {
  mode_ = Motion::NONE;
  active_ = stopped_ = released_ = pressed_ = false;
  app_ = permit_ = candidate_ = {};
  twist_ = geometry_msgs::msg::Twist{};
  closed_ms_ = now_;
  reason_ = reason;
}

void Authority::block(const std::string & reason, std::uint64_t now_ms) {
  if (advance(now_ms)) block(reason);
}

bool Authority::active_at(std::uint64_t now_ms) {
  return advance(now_ms) && active_;
}

const char * Authority::missing() const {
  if (!app_.seq) return "WAIT_APP";
  if (mode_ == Motion::AUTO) {
    if (!permit_.seq) return "WAIT_PERMIT";
    if (!candidate_.seq) return "WAIT_NAV";
  } else {
    if (!released_) return "WAIT_RELEASE";
    if (!pressed_) return "WAIT_TELEOP";
  }
  return nullptr;
}

bool Authority::advance(std::uint64_t now_ms) {
  if (now_ms < now_ || now_ms > std::numeric_limits<std::uint64_t>::max() - app_ms) {
    health_until_ = 0;
    block("CLOCK_INVALID");
    return false;
  }
  now_ = now_ms;
  if (!owned()) return true;
  // Check each established lease before any refresh, even while still waiting
  // for a different stream. No delayed callback may bridge a missed deadline.
  if (now_ms >= health_until_) {
    block("HEALTH_STALE");
  } else if (app_.seq ? now_ms >= app_.expires_ms : now_ms - acquired_ms_ >= app_ms) {
    block("APP_EXPIRED");
  } else if (permit_.seq && now_ms >= permit_.expires_ms) {
    block("PERMIT_EXPIRED");
  } else if (candidate_.seq && now_ms >= candidate_.expires_ms) {
    // A release is an interlock event, not a motion candidate. Only a new
    // press following that release can start a TELEOP motion lease.
    if (mode_ == Motion::AUTO) block("NAV_EXPIRED");
    else if (pressed_) block("TELEOP_EXPIRED");
  }
  return true;
}

void Authority::health(bool ready, bool stopped, std::uint64_t now_ms) {
  health(ready, stopped, now_ms, now_ms);
}

void Authority::health(bool ready, bool stopped, std::uint64_t assessed_ms, std::uint64_t now_ms) {
  if (!advance(now_ms)) return;
  // Check the previous assessment before replacing its deadline. Several
  // different simulation stamps may fall in the same host millisecond.
  const bool stale = assessed_ms < assessed_ms_ || assessed_ms > now_ms ||
    now_ms - assessed_ms >= health_ms;
  if (!ready || stale) {
    stopped_ = false;
    health_until_ = 0;
    if (owned()) block(stale ? "HEALTH_STALE" : "HEALTH_UNSAFE");
    return;
  }
  assessed_ms_ = assessed_ms;
  health_until_ = assessed_ms + health_ms;
  stopped_ = stopped && assessed_ms >= closed_ms_;
}

void Authority::request(const Request & r, std::uint64_t now_ms) {
  if (!advance(now_ms) || !run_id_ || r.run_id != run_id_) return;
  // STOP can only remove authority. Delays and stream ordering must not suppress it.
  if (r.kind == Request::STOP) {
    block("STOP");
    return;
  }
  if (!r.seq || !r.generation) return;
  if (r.kind == Request::ACQUIRE_AUTO || r.kind == Request::ACQUIRE_TELEOP) {
    if (mode_ != Motion::NONE || r.generation <= generation_ || !stopped_ ||
        now_ms >= health_until_ || r.issued_ms < closed_ms_ || r.issued_ms > now_ms ||
        now_ms - r.issued_ms >= candidate_ms)
      return;
    acquired_ms_ = r.issued_ms;
    generation_ = r.generation;
    mode_ = r.kind == Request::ACQUIRE_AUTO ? Motion::AUTO : Motion::TELEOP;
    return;
  }
  if (mode_ == Motion::NONE || r.generation != generation_) return;

  Lease * stream;
  std::uint64_t lifetime;
  if (r.kind == Request::APP) {
    stream = &app_;
    lifetime = app_ms;
  } else if (r.kind == Request::PERMIT && mode_ == Motion::AUTO) {
    stream = &permit_;
    lifetime = permit_ms;
  } else if ((r.kind == Request::NAV && mode_ == Motion::AUTO) ||
             (r.kind == Request::TELEOP && mode_ == Motion::TELEOP)) {
    stream = &candidate_;
    lifetime = candidate_ms;
  } else {
    return;
  }
  if (r.seq <= stream->seq || r.issued_ms < acquired_ms_ || r.issued_ms < stream->issued_ms)
    return;
  if (r.issued_ms > now_ms) {
    block("CLOCK_INVALID");
    return;
  }
  if (now_ms - r.issued_ms >= lifetime) return;
  *stream = {r.seq, r.issued_ms, r.issued_ms + lifetime};
  if (stream != &candidate_) return;

  if (mode_ == Motion::TELEOP) {
    if (!r.deadman) {
      if (active_) {
        block("DEADMAN_RELEASED");
      } else {
        released_ = true;
        pressed_ = false;
        twist_ = geometry_msgs::msg::Twist{};
      }
      return;
    }
    if (!released_) return;
    pressed_ = true;
  }
  if (!valid_twist(r.twist)) {
    block("INVALID_TWIST");
    return;
  }
  twist_ = r.twist;
}

Motion Authority::tick(std::uint64_t now_ms) {
  advance(now_ms);
  constexpr auto max_seq = std::numeric_limits<std::uint32_t>::max();
  if (output_seq_ >= max_seq - 1) block("SEQUENCE_EXHAUSTED");
  if (output_seq_ < max_seq) ++output_seq_;
  Motion out;
  out.run_id = run_id_;
  out.generation = generation_;
  out.seq = output_seq_;
  out.issued_ms = out.expires_ms = now_ms;
  out.mode = mode_;
  if (mode_ == Motion::NONE) {
    out.reason = reason_;
  } else if (const auto * wait = missing()) {
    out.reason = wait;
  } else {
    active_ = out.active = true;
    out.reason = "ACTIVE";
    out.twist = twist_;
    out.expires_ms = std::min({now_ms + output_ms, health_until_, app_.expires_ms,
                               candidate_.expires_ms});
    if (mode_ == Motion::AUTO) out.expires_ms = std::min(out.expires_ms, permit_.expires_ms);
  }
  return out;
}
}  // namespace hn_device
