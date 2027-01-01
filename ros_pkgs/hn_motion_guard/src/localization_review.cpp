// SPDX-License-Identifier: Apache-2.0
#include "hn_motion_guard/localization_review.hpp"

#include <algorithm>
#include <charconv>
#include <cstring>
#include <sys/socket.h>
#include <sys/un.h>

namespace hn_motion_guard {

bool review_channel(int fd) {
  int type = 0;
  socklen_t size = sizeof(type);
  if (fd < 3 || getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &size) || type != SOCK_DGRAM)
    return false;
  sockaddr_un address{};
  auto * endpoint = reinterpret_cast<sockaddr *>(&address);
  size = sizeof(address);
  if (getsockname(fd, endpoint, &size) || address.sun_family != AF_UNIX ||
      size != offsetof(sockaddr_un, sun_path)) return false;
  size = sizeof(address);
  return !getpeername(fd, endpoint, &size) && address.sun_family == AF_UNIX &&
         size == offsetof(sockaddr_un, sun_path);
}

Time receive_review(int fd) {
  char packet[32];
  const auto n = recv(fd, packet, sizeof(packet), MSG_DONTWAIT | MSG_TRUNC);
  if (n <= 6 || n > static_cast<ssize_t>(sizeof(packet)) ||
      std::memcmp(packet, "CHECK ", 6) || packet[6] == '0') return 0;
  Time stamp = 0;
  const auto result = std::from_chars(packet + 6, packet + n, stamp);
  return result.ec == std::errc{} && result.ptr == packet + n && stamp > 0 ? stamp : 0;
}

void LocalizationReview::observe(const Decision & previous, const Decision & next,
                                 const Inputs & inputs, Time now) {
  if (!previous.held && next.held) {
    held_ms_ = now / ms;
    epoch_ = inputs.epoch_start;
    permitted_ = previous.auto_eligible && next.reason == "LOCALIZATION_LOST";
    reported_.fill(0);
  }
  if (!next.held || next.estop_latched || now < last_ || inputs.epoch_start != epoch_)
    permitted_ = false;
  last_ = now;
  if (!permitted_) return;
  // evaluate() gives the first failing source. Check every other input even
  // while loss of tracking would mask a simultaneous scan, pose or battery fault.
  auto independent = inputs;
  independent.tracking = true;
  if (!evaluate({}, independent, now).auto_eligible) permitted_ = false;
  if (!next.resume_eligible || !next.stop_confirmed) reported_.fill(0);
}

void LocalizationReview::published(const Decision & decision, Time now) {
  if (permitted_ && decision.held && decision.stop_confirmed && decision.resume_eligible &&
      now / ms > held_ms_) {
    reported_[cursor_] = now / ms;
    cursor_ = (cursor_ + 1) % reported_.size();
  }
}

bool LocalizationReview::confirm(Time issued_ms, Decision & current, const Inputs & inputs, Time now) {
  const auto check = evaluate(current, inputs, now);
  observe(current, check, inputs, now);
  if (!permitted_ || !check.resume_eligible || !check.stop_confirmed || issued_ms <= held_ms_ ||
      issued_ms > now / ms || now / ms - issued_ms >= 100 ||
      std::find(reported_.begin(), reported_.end(), issued_ms) == reported_.end()) return false;
  // Only eligibility is reconsidered. GuardNav still requires a new generation,
  // an operator heartbeat, and a matched command before it can issue velocity.
  permitted_ = false;
  reported_.fill(0);
  current.held = false;
  current = evaluate(current, inputs, now);
  return true;
}

}  // namespace hn_motion_guard
