// SPDX-License-Identifier: Apache-2.0
#include "hn_device/joint_control.hpp"
#include <utility>

namespace hn_device {
namespace protocol = hn_device_protocol;

bool EarlyJoint::hold(const JointSample & sample, const Grants & grants, const JointContext & ctx) {
  const auto & grant = sample.grant;
  if (pending() || grant.seq <= grants.last_observed_seq() ||
      grant.generation != ctx.identity.generation || (ctx.moving && !grants.live(ctx.now_ms)) ||
      !ctx.feedback_ok || !ctx.beacon || !valid_motion(grant, ctx.identity.host_boot, ctx.now_ms) ||
      sample.sampled_ms < grant.issued_ms || sample.sampled_ms > ctx.now_ms || !valid_targets(sample)) {
    clear();
    return false;
  }
  received_ms_ = ctx.now_ms;
  sample_ = sample;
  return true;
}

std::optional<JointSample> EarlyJoint::take(const Motion & observed, std::uint64_t now) {
  if (!pending() || expired(now) || sample_->grant != observed) {
    clear();
    return std::nullopt;
  }
  auto reply = std::move(sample_);
  clear();
  return reply;
}

JointResult prepare_joint_batch(const protocol::Profile & profile, Grants & grants,
                                const JointContext & ctx, const JointSample & sample,
                                protocol::Batch & output) {
  output = {};
  const auto reject = [&](JointResult reason) {
    grants.clear();
    return reason;
  };
  const auto & grant = sample.grant;
  if (!ctx.moving || grant.generation != ctx.identity.generation ||
      !valid_motion(grant, ctx.identity.host_boot, ctx.now_ms) ||
      !grants.consume(sample, ctx.now_ms) || !valid_targets(sample))
    return reject(JointResult::Unauthorized);
  if (!ctx.feedback_ok || !ctx.beacon) return reject(JointResult::FeedbackLost);

  // consume() bounds sampled_ms between issue and now. Preserve the
  // original exclusive expiry even if this invocation was delayed.
  const auto ttl = static_cast<std::uint32_t>(grant.expires_ms - sample.sampled_ms);
  const protocol::Timing timing{sample.sampled_ms, ttl, ctx.now_ms, *ctx.beacon};
  if (protocol::encode_command(profile, ctx.identity, grant.seq, sample.command, timing, output)
      != protocol::Error::Ok)
    return reject(JointResult::EncodeRejected);
  return JointResult::Ready;
}
}  // namespace hn_device
