// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "hn_device/sim.hpp"
#include <algorithm>
#include <deque>

namespace hn_device {
// Both approval points must have observed the identical grant independently.
// An unchanged velocity may span timer cycles. A velocity change discards old
// replies without extending the policy watchdog. Only a valid reply renews it.
class Grants {
public:
  void discard_pending() { pending_.clear(); }
  void clear() {
    discard_pending();
    policy_until_ = 0;
  }
  bool live(std::uint64_t now) const { return now < policy_until_; }
  // Run-wide high-water mark, not proof that a grant is still pending.
  std::uint32_t last_observed_seq() const { return highest_; }

  bool observe(const Motion & m, std::uint32_t run, std::uint64_t now) {
    if (!valid_motion(m, run, now) || m.seq <= highest_ || m.generation < generation_ ||
        m.issued_ms < last_issued_) return false;
    if (m.generation != generation_) {
      clear();
      generation_ = m.generation;
      mode_ = m.mode;
      policy_until_ = m.expires_ms;
    } else if (!live(now) || m.mode != mode_) {
      return false;
    }
    if (!pending_.empty() && pending_.back().twist != m.twist) discard_pending();
    highest_ = m.seq;
    last_issued_ = m.issued_ms;
    pending_.push_back(m);
    while (pending_.size() > 4) pending_.pop_front();
    return true;
  }

  bool consume(const JointSample & m, std::uint64_t now) {
    if (!live(now) || m.sampled_ms < m.grant.issued_ms || m.sampled_ms > now ||
        now >= m.grant.expires_ms)
      return false;
    const auto grant = std::find(pending_.begin(), pending_.end(), m.grant);
    if (grant == pending_.end()) return false;
    pending_.erase(pending_.begin(), grant + 1);
    policy_until_ = m.grant.expires_ms;
    return true;
  }

private:
  std::deque<Motion> pending_;
  std::uint32_t highest_{}, generation_{};
  std::uint64_t last_issued_{}, policy_until_{};
  std::uint8_t mode_{Motion::NONE};
};
}  // namespace hn_device
