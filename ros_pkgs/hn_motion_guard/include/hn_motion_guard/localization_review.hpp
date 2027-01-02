// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "hn_motion_guard/model.hpp"

namespace hn_motion_guard {

// SIM only. The parent passes the receiving end of a private Unix datagram pair.
// No endpoint is opened and no ROS request, status or diagnostic can release a hold.
bool review_channel(int fd);
Time receive_review(int fd);

class LocalizationReview {
 public:
  void observe(const Decision & previous, const Decision & next, const Inputs & inputs, Time now);
  void published(const Decision & decision, Time now);
  bool confirm(Time issued_ms, Decision & current, const Inputs & inputs, Time now);

 private:
  bool permitted_ = false;
  Time held_ms_ = 0, last_ = 0, epoch_ = -1;
  // Only the last 100 ms of the 50 Hz publisher can be used.
  std::array<Time, 6> reported_{};
  std::size_t cursor_ = 0;
};

}  // namespace hn_motion_guard
