// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <optional>
#include "hn_device/grants.hpp"
#include <hn_device_protocol/host.hpp>

namespace hn_device {

// Internal SIM boundary shared by AUTO and TELEOP. No publisher, clock
// refresh, actuator transport, or fallback output. The owning Device keeps
// writer authentication, ACK watchdog, feedback checks and STOP publication.
enum class JointResult { Ready, Unauthorized, FeedbackLost, EncodeRejected };

struct JointContext {
  hn_identity identity;
  std::uint64_t now_ms;
  bool moving;
  bool feedback_ok;
  std::optional<hn_device_protocol::Beacon> beacon;
};

// Different DDS topics can dispatch in either order. Store at most one
// unconfirmed reply, without granting motion or changing either watchdog.
class EarlyJoint {
public:
  bool hold(const JointSample & sample, const Grants & grants, const JointContext & ctx);
  bool pending() const { return sample_.has_value(); }
  bool expired(std::uint64_t now) const {
    return sample_ && (now < received_ms_ || now - received_ms_ >= 5 || now >= sample_->grant.expires_ms);
  }
  std::optional<JointSample> take(const Motion & observed, std::uint64_t now);
  void clear() { sample_.reset(); }

private:
  std::optional<JointSample> sample_;
  std::uint64_t received_ms_{};
};

// An observed grant is consumed once. Any error clears pending grants and
// all frames. The caller must revoke the generation before accepting more work.
[[nodiscard]] JointResult prepare_joint_batch(
  const hn_device_protocol::Profile & profile, Grants & grants, const JointContext & context,
  const JointSample & sample, hn_device_protocol::Batch & output);
}  // namespace hn_device
