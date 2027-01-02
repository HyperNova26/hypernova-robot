// SPDX-License-Identifier: Apache-2.0
#include "hn_device/joint_control.hpp"

#include <gtest/gtest.h>
#include <hn_receiver.h>
#include <hn_sim_guard.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace hn_device {
namespace {
using Targets = hn_interfaces::msg::JointTargets;
constexpr float infinity = std::numeric_limits<float>::infinity();
constexpr float nan_value = std::numeric_limits<float>::quiet_NaN();

JointSample standing() {
  JointSample s;
  s.command.mode = s.command.MODE_ACTIVE;
  auto & t = s.command.targets;
  for (const std::string leg : {"FL", "FR", "RL", "RR"}) {
    for (const std::string joint : {"hip", "thigh", "calf"})
      t.name.push_back(leg + "_" + joint + "_joint");
  }
  t.position = {0.1f, 0.8f, -1.5f, -0.1f, 0.8f, -1.5f,
                0.1f, 1.0f, -1.5f, -0.1f, 1.0f, -1.5f};
  t.velocity.assign(HN_AXES, 0.0f);
  t.effort.assign(HN_AXES, 0.0f);
  t.kp.assign(HN_AXES, 25.0f);
  t.kd.assign(HN_AXES, 0.5f);
  return s;
}

Motion grant() {
  Motion m;
  m.run_id = 12;
  m.generation = 3;
  m.seq = 4;
  m.mode = Motion::AUTO;
  m.active = true;
  m.issued_ms = 1000;
  m.expires_ms = 1080;
  return m;
}

std::array<hn_target, HN_AXES> standing_wire() {
  std::array<hn_target, HN_AXES> axes{};
  const auto t = standing().command.targets;
  for (unsigned i = 0; i < HN_AXES; ++i) {
    axes[i].q_mrad = std::lround(t.position[i] * 1000.);
    axes[i].kp_centi = 2500;
    axes[i].kd_milli = 500;
  }
  return axes;
}

TEST(McuLimits, ValidCrcDoesNotAuthorizeAnUnsafeBatch) {
  namespace protocol = hn_device_protocol;
  const auto id = identity(12, 3);
  const protocol::Timing timing{1012, 68, 1020, {id, 200, 1010}};
  hn_receiver rx{};
  ASSERT_TRUE(hn_bind_checked(&rx, id, 200, hn_sim_targets_valid));
  for (unsigned seq : {1u, 2u}) {
    auto s = standing();
    s.command.targets.position[0] = .300f;
    s.command.targets.position[1] = seq == 1 ? .905f : .906f;
    ASSERT_EQ(valid_targets(s), seq == 1);
    // Direct encoder fixture bypasses the host check, even for the invalid proposal.
    protocol::Batch batch;
    ASSERT_EQ(protocol::encode_command(protocol::profile(id.board), id, seq,
              s.command, timing, batch), protocol::Error::Ok);
    ASSERT_EQ(batch.count, HN_LEGS);
    for (unsigned i = 0; i < batch.count; ++i) {
      const auto result = hn_receive(&rx, &batch.frames[i], 210 + 5 * seq + i);
      ASSERT_EQ(result, seq == 2 && i == HN_LEGS - 1 ? HN_BLOCKED : HN_OK);
    }
    ASSERT_EQ(hn_apply(&rx, 214 + 5 * seq), seq == 1);
    EXPECT_EQ(rx.accepted, 1u);
    EXPECT_EQ(rx.applied, 1u);
    EXPECT_EQ(rx.output[1].q_mrad, seq == 1 ? 905 : 0);
  }
  EXPECT_FALSE(rx.bound || rx.active || rx.ready);
}

TEST(McuLimits, AllSlotsCheckSignedFieldsAndGainsBeforeAcceptance) {
  EXPECT_FALSE(hn_sim_targets_valid(nullptr));
  for (unsigned i = 0; i < HN_AXES; ++i) {
    SCOPED_TRACE(i);
    auto axes = standing_wire();
    auto & v = axes[i];
    for (const int sign : {-1, 1}) {
      v.dq_mrad_s = sign * 30000;
      v.tau_mNm = sign * 23700;
      EXPECT_TRUE(hn_sim_targets_valid(axes.data()));
      v.dq_mrad_s += sign;
      EXPECT_FALSE(hn_sim_targets_valid(axes.data()));
      v.dq_mrad_s = 0;
      v.tau_mNm += sign;
      EXPECT_FALSE(hn_sim_targets_valid(axes.data()));
      v.tau_mNm = 0;
    }
    ++v.kp_centi;
    EXPECT_FALSE(hn_sim_targets_valid(axes.data()));
    --v.kp_centi;
    ++v.kd_milli;
    EXPECT_FALSE(hn_sim_targets_valid(axes.data()));
  }
}

TEST(SimWire, IdentityAndEveryByteSurviveTheRosEnvelope) {
  const auto id = identity(1234, 9);
  EXPECT_EQ(id.board, HN_R7);
  EXPECT_EQ(id.config, HN_CONFIG_R7);
  EXPECT_EQ(id.host_boot, 1234u);
  EXPECT_EQ(id.mcu_boot, 1234u);
  EXPECT_EQ(id.generation, 9u);
  hn_message message{};
  message.identity = id;
  message.kind = HN_STATUS;
  message.seq = 7;
  hn_frame wire{};
  ASSERT_TRUE(hn_encode(&message, &wire));
  const auto decoded = unpack(pack(wire));
  ASSERT_TRUE(hn_decode(&decoded, &message));
  EXPECT_EQ(message.seq, 7u);
  EXPECT_EQ(message.identity.generation, 9u);

  // Even malformed lengths and reserved bytes must reach the receiver unmodified.
  wire.len = HN_LEN - 1;
  for (unsigned i = 0; i < HN_LEN; ++i) wire.data[i] = static_cast<std::uint8_t>(255 - i);
  const auto envelope = pack(wire);
  EXPECT_EQ(envelope.id, wire.id);
  EXPECT_EQ(envelope.len, wire.len);
  EXPECT_TRUE(std::equal(envelope.data.begin(), envelope.data.end(), wire.data));
  const auto copy = unpack(envelope);
  EXPECT_EQ(copy.id, wire.id);
  EXPECT_EQ(copy.len, wire.len);
  EXPECT_TRUE(std::equal(envelope.data.begin(), envelope.data.end(), copy.data));
  EXPECT_FALSE(hn_decode(&copy, &message));
}

TEST(SimMotion, RequiresMatchingRunLiveOwnerAndNonzeroSequence) {
  auto m = grant();
  EXPECT_TRUE(valid_motion(m, 12, 1000));
  EXPECT_FALSE(valid_motion(m, 13, 1000));
  m.mode = Motion::TELEOP;
  EXPECT_TRUE(valid_motion(m, 12, 1000));
  m.mode = Motion::NONE;
  EXPECT_FALSE(valid_motion(m, 12, 1000));
  m.mode = 255;
  EXPECT_FALSE(valid_motion(m, 12, 1000));
  m = grant();
  m.seq = 0;
  EXPECT_FALSE(valid_motion(m, 12, 1000));
  m = grant();
  m.generation = 0;
  EXPECT_FALSE(valid_motion(m, 12, 1000));
  m = grant();
  m.active = false;
  EXPECT_FALSE(valid_motion(m, 12, 1000));
}

TEST(SimMotion, LifetimeIsBoundedAndExpiryIsExclusive) {
  auto m = grant();
  EXPECT_FALSE(valid_motion(m, 12, 999));
  EXPECT_TRUE(valid_motion(m, 12, 1079));
  EXPECT_FALSE(valid_motion(m, 12, 1080));
  m.expires_ms = 1081;
  EXPECT_FALSE(valid_motion(m, 12, 1000));
  m.expires_ms = m.issued_ms;
  EXPECT_FALSE(valid_motion(m, 12, 1000));
}

TEST(SimMotion, OnlyFinitePlanarTwistsWithinTheSpeedEnvelope) {
  auto m = grant();
  auto & v = m.twist;
  v.linear.x = 0.6;
  v.linear.y = -0.8;
  v.angular.z = -1.5;
  EXPECT_TRUE(valid_motion(m, 12, 1000));
  v.linear.x = 0.61;
  EXPECT_FALSE(valid_motion(m, 12, 1000));
  v.linear.x = 0;
  v.angular.z = 1.501;
  EXPECT_FALSE(valid_motion(m, 12, 1000));
  v = geometry_msgs::msg::Twist{};
  for (double * field : {&v.linear.z, &v.angular.x, &v.angular.y}) {
    *field = 0.001;
    EXPECT_FALSE(valid_motion(m, 12, 1000));
    *field = 0;
  }
  for (double * field : {&v.linear.x, &v.linear.y, &v.linear.z,
                         &v.angular.x, &v.angular.y, &v.angular.z}) {
    for (float value : {infinity, -infinity, nan_value}) {
      *field = value;
      EXPECT_FALSE(valid_motion(m, 12, 1000));
    }
    *field = 0;
  }
}

TEST(SimTargets, RequiresActiveAndExactlyTwelveEntriesInEveryArray) {
  auto s = standing();
  ASSERT_TRUE(valid_targets(s));
  s.command.mode = s.command.MODE_HOLD;
  EXPECT_FALSE(valid_targets(s));
  const auto check = [](auto member) {
    auto sample = standing();
    auto & values = sample.command.targets.*member;
    values.pop_back();
    EXPECT_FALSE(valid_targets(sample));
    values.resize(HN_AXES + 1);
    EXPECT_FALSE(valid_targets(sample));
  };
  check(&Targets::name);
  for (auto member : {&Targets::position, &Targets::velocity, &Targets::effort,
                      &Targets::kp, &Targets::kd}) check(member);
}

TEST(SimTargets, RejectsNonfiniteValuesInEveryNumericField) {
  for (auto member : {&Targets::position, &Targets::velocity, &Targets::effort,
                      &Targets::kp, &Targets::kd}) {
    for (float value : {nan_value, infinity, -infinity}) {
      auto s = standing();
      (s.command.targets.*member).back() = value;
      EXPECT_FALSE(valid_targets(s));
    }
  }
}

TEST(SimTargets, ReorderingPreservesNamedLimitsAndDuplicateNamesAreInvalid) {
  auto s = standing();
  auto & t = s.command.targets;
  std::swap(t.name[0], t.name[8]);
  std::swap(t.position[0], t.position[8]);
  ASSERT_TRUE(valid_targets(s));
  t.position[8] = 0.30f;
  t.position[1] = 0.91f;
  EXPECT_FALSE(valid_targets(s));  // FL hip still constrains FL thigh after the swap.
  t.position[1] = 0.8f;
  t.name[8] = "unmapped_joint";
  EXPECT_FALSE(valid_targets(s));
  t.name[8] = t.name[6];
  EXPECT_FALSE(valid_targets(s));
}

TEST(SimTargets, V01CommandIntervalsIncludeEndpointsOnly) {
  // Independent expected command bounds in rad, not the narrower soft penalties.
  constexpr float bounds[HN_AXES][2] = {
    {-0.15f, 0.30f}, {0.25f, 1.20f}, {-2.1f, -0.9f},
    {-0.30f, 0.15f}, {0.25f, 1.20f}, {-2.1f, -0.9f},
    {-0.15f, 0.30f}, {0.30f, 1.40f}, {-2.1f, -0.9f},
    {-0.30f, 0.15f}, {0.30f, 1.40f}, {-2.1f, -0.9f}};
  for (unsigned i = 0; i < HN_AXES; ++i) {
    auto s = standing();
    SCOPED_TRACE(s.command.targets.name[i]);
    auto & q = s.command.targets.position[i];
    for (unsigned side : {0u, 1u}) {
      q = bounds[i][side];
      EXPECT_TRUE(valid_targets(s));
      auto axes = standing_wire();
      axes[i].q_mrad = std::lround(q * 1000.);
      EXPECT_TRUE(hn_sim_targets_valid(axes.data()));
      axes[i].q_mrad += side ? 1 : -1;
      EXPECT_FALSE(hn_sim_targets_valid(axes.data()));
      q = std::nextafter(q, side ? infinity : -infinity);
      EXPECT_FALSE(valid_targets(s));
    }
  }
}

TEST(SimTargets, FrontEnvelopeMirrorsOutwardHipsAndExcludesRearLegs) {
  for (unsigned i : {0u, 3u}) {
    auto s = standing();
    auto & q = s.command.targets.position;
    const float sign = i == 0 ? 1.0f : -1.0f;
    q[i] = sign * 0.30f;
    q[i + 1] = 0.905f;
    EXPECT_TRUE(valid_targets(s));
    q[i + 1] = 0.906f;
    EXPECT_FALSE(valid_targets(s));
    q[i] = -sign * 0.15f;
    q[i + 1] = 1.20f;
    q[i + 6] = sign * 0.30f;
    q[i + 7] = 1.40f;
    EXPECT_TRUE(valid_targets(s));
  }
}

TEST(SimTargets, BothFloatingAndWireRoundedAnglesMustPass) {
  auto s = standing();
  auto & q = s.command.targets.position;
  q[0] = 0.2006f;
  q[1] = 1.06855f;
  ASSERT_LT(q[1] + 1.65 * q[0], 1.40);
  ASSERT_GT(std::round(1000.0 * q[1]) + 1.65 * std::round(1000.0 * q[0]), 1400.0);
  EXPECT_FALSE(valid_targets(s));  // 1.39954 rad becomes 1400.65 mrad.
  q[1] = 1.068f;
  EXPECT_TRUE(valid_targets(s));
  q[0] = 0.2001f;
  q[1] = 1.0701f;
  EXPECT_FALSE(valid_targets(s));  // Rounding back to 1400 mrad cannot rescue an unsafe input.
}

TEST(SimTargets, VelocityEffortAndGainsUseTheirOwnLimits) {
  const auto check = [](auto member, float lo, float hi) {
    auto s = standing();
    auto & v = (s.command.targets.*member)[7];
    v = lo;
    EXPECT_TRUE(valid_targets(s));
    v = std::nextafter(lo, -infinity);
    EXPECT_FALSE(valid_targets(s));
    v = hi;
    EXPECT_TRUE(valid_targets(s));
    v = std::nextafter(hi, infinity);
    EXPECT_FALSE(valid_targets(s));
  };
  check(&Targets::velocity, -30.0f, 30.0f);
  check(&Targets::effort, -23.7f, 23.7f);
  check(&Targets::kp, 0.0f, 25.0f);
  check(&Targets::kd, 0.0f, 0.5f);
}

TEST(SimTargets, EveryFrontMilliradianPairMatchesTheTeamEnvelope) {
  for (int leg : {0, 1}) {
    auto s = standing();
    auto axes = standing_wire();
    auto & q = s.command.targets.position;
    int ok = 0;
    for (int h = -150; h <= 300; ++h) {
      axes[3 * leg].q_mrad = leg ? -h : h;
      q[3 * leg] = (leg ? -h : h) / 1000.f;
      for (int t = 250; t <= 1200; ++t) {
        axes[3 * leg + 1].q_mrad = t;
        q[3 * leg + 1] = t / 1000.f;
        const bool expected = 20 * t + 33 * std::max(h, 0) <= 28000;
        ASSERT_EQ(hn_sim_targets_valid(axes.data()), expected) << leg << " " << h << " " << t;
        ASSERT_EQ(valid_targets(s), expected) << leg << " " << h << " " << t;
        ok += expected;
      }
    }
    EXPECT_EQ(ok, 402297);
  }
}

TEST(SimTargets, OutwardFloatStepCannotHideBehindExactMilliradianEdge) {
  for (int leg : {0, 1}) {
    for (int h : {160, 180, 200}) {
      auto s = standing();
      auto & q = s.command.targets.position;
      q[3 * leg] = (leg ? -h : h) / 1000.f;
      auto & t = q[3 * leg + 1];
      t = (1400 - 33 * h / 20) / 1000.f;
      ASSERT_TRUE(valid_targets(s));
      t = std::nextafter(t, infinity);
      EXPECT_FALSE(valid_targets(s));
    }
  }
}

TEST(JointControl, AutoAndTeleopShareOneSingleUsePreparationPath) {
  namespace protocol = hn_device_protocol;
  const auto id = identity(12, 3);
  const auto profile = protocol::profile(id.board);
  const JointContext ctx{id, 1020, true, true, protocol::Beacon{id, 200, 1010}};
  protocol::Batch batches[2];
  for (int i : {0, 1}) {
    Grants grants;
    auto s = standing();
    s.grant = grant();
    s.grant.mode = i ? Motion::TELEOP : Motion::AUTO;
    s.grant.twist.linear.x = .45;
    s.sampled_ms = 1012;
    ASSERT_TRUE(grants.observe(s.grant, 12, 1002));
    ASSERT_EQ(prepare_joint_batch(profile, grants, ctx, s, batches[i]), JointResult::Ready);
    EXPECT_EQ(batches[i].count, HN_LEGS);
    EXPECT_EQ(batches[i].source_ms, 1012u);
    EXPECT_EQ(batches[i].host_expiry_ms, 1080u);
    auto stale = batches[i];
    EXPECT_EQ(prepare_joint_batch(profile, grants, ctx, s, stale), JointResult::Unauthorized);
    EXPECT_EQ(stale.count, 0u);
    EXPECT_FALSE(grants.live(1020));
  }
  for (unsigned i = 0; i < HN_LEGS; ++i)
    EXPECT_EQ(pack(batches[0].frames[i]), pack(batches[1].frames[i]));
}

TEST(JointControl, NoBatchForMissingProofExpiredMotionOrInvalidTargets) {
  namespace protocol = hn_device_protocol;
  const auto id = identity(12, 3);
  const auto profile = protocol::profile(id.board);
  for (int fault = 0; fault < 11; ++fault) {
    SCOPED_TRACE(fault);
    JointContext ctx{id, 1020, true, true, protocol::Beacon{id, 200, 1010}};
    auto s = standing();
    s.grant = grant();
    s.sampled_ms = 1012;
    Grants grants;
    if (fault) ASSERT_TRUE(grants.observe(s.grant, 12, 1002));
    auto expected = JointResult::Unauthorized;
    switch (fault) {
      case 1: ctx.moving = false; break;
      case 2: ctx.now_ms = 1080; break;
      case 3: s.grant.mode = Motion::TELEOP; break;
      case 4: s.command.targets.position[0] = .301f; break;
      case 5: s.sampled_ms = 1021; break;
      case 6: ++ctx.identity.generation; break;
      case 7: ctx.feedback_ok = false; expected = JointResult::FeedbackLost; break;
      case 8: ctx.beacon.reset(); expected = JointResult::FeedbackLost; break;
      case 9: ctx.beacon->received_ms = 910; expected = JointResult::EncodeRejected; break;
      case 10: ++ctx.identity.host_boot; break;
    }
    protocol::Batch batch;
    batch.count = HN_LEGS;
    EXPECT_EQ(prepare_joint_batch(profile, grants, ctx, s, batch), expected);
    EXPECT_EQ(batch.count, 0u);
    EXPECT_FALSE(grants.live(1020));
  }
}

class EarlyJointTest : public ::testing::Test {
protected:
  const hn_identity id = identity(12, 3);
  JointContext ctx{id, 1020, false, true, hn_device_protocol::Beacon{id, 200, 1010}};
  JointSample sample = standing();
  Grants grants;
  EarlyJoint early;

  void SetUp() override {
    sample.grant = grant();
    sample.sampled_ms = 1019;
  }
};

TEST_F(EarlyJointTest, FirstReplyWaitsForIndependentObservationAndKeepsOriginalDeadline) {
  ASSERT_TRUE(early.hold(sample, grants, ctx));
  ASSERT_TRUE(early.pending());
  EXPECT_EQ(grants.last_observed_seq(), 0u);
  EXPECT_FALSE(grants.live(ctx.now_ms));
  ctx.now_ms += 4;
  const auto observed = sample.grant;
  ASSERT_TRUE(grants.observe(observed, 12, ctx.now_ms));
  ctx.moving = true;
  auto reply = early.take(observed, ctx.now_ms);
  ASSERT_TRUE(reply.has_value());
  EXPECT_EQ(*reply, sample);
  EXPECT_FALSE(early.pending());
  EXPECT_FALSE(early.take(observed, ctx.now_ms));
  hn_device_protocol::Batch batch;
  const auto profile = hn_device_protocol::profile(id.board);
  ASSERT_EQ(prepare_joint_batch(profile, grants, ctx, *reply, batch), JointResult::Ready);
  EXPECT_EQ(batch.source_ms, 1019u);
  EXPECT_EQ(batch.host_expiry_ms, 1080u);
  EXPECT_EQ(batch.count, HN_LEGS);
  EXPECT_FALSE(early.hold(sample, grants, ctx));  // Already consumed.
  EXPECT_EQ(prepare_joint_batch(profile, grants, ctx, *reply, batch), JointResult::Unauthorized);
  EXPECT_EQ(batch.count, 0u);
}

TEST_F(EarlyJointTest, EchoingEmbeddedGrantCannotAuthorizeTheResponse) {
  ASSERT_TRUE(early.hold(sample, grants, ctx));
  auto reply = early.take(sample.grant, ctx.now_ms);
  ASSERT_TRUE(reply.has_value());
  ctx.moving = true;
  hn_device_protocol::Batch batch;
  EXPECT_EQ(prepare_joint_batch(hn_device_protocol::profile(id.board), grants, ctx, *reply, batch),
            JointResult::Unauthorized);
  EXPECT_EQ(batch.count, 0u);
  EXPECT_FALSE(grants.live(ctx.now_ms));
}

TEST_F(EarlyJointTest, ExclusiveDeadlineIsEarlierOfFiveMillisecondsAndGrantExpiry) {
  ASSERT_TRUE(early.hold(sample, grants, ctx));
  EXPECT_TRUE(early.expired(ctx.now_ms - 1));
  EXPECT_FALSE(early.take(sample.grant, ctx.now_ms - 1));
  for (const auto expiry : {1023u, 1025u, 1080u}) {
    sample.grant.expires_ms = expiry;
    const auto limit = std::min(1025u, expiry);
    ASSERT_TRUE(early.hold(sample, grants, ctx));
    EXPECT_FALSE(early.expired(limit - 1));
    EXPECT_TRUE(early.expired(limit));
    EXPECT_FALSE(early.take(sample.grant, limit));
    EXPECT_FALSE(early.pending());
    EXPECT_FALSE(early.expired(limit + 1));
  }
}

TEST_F(EarlyJointTest, DelayedMotionObservationDoesNotBypassFeedbackRecheck) {
  ASSERT_TRUE(early.hold(sample, grants, ctx));
  ++ctx.now_ms;
  ASSERT_TRUE(grants.observe(sample.grant, 12, ctx.now_ms));
  auto reply = early.take(sample.grant, ctx.now_ms);
  ASSERT_TRUE(reply.has_value());
  ctx.moving = true;
  ctx.feedback_ok = false;
  hn_device_protocol::Batch batch;
  EXPECT_EQ(prepare_joint_batch(hn_device_protocol::profile(id.board), grants, ctx, *reply, batch),
            JointResult::FeedbackLost);
  EXPECT_EQ(batch.count, 0u);
  EXPECT_FALSE(grants.live(ctx.now_ms));
}

TEST_F(EarlyJointTest, NeverRefreshesAnExistingWatchdogOrWaitsForOlderSequence) {
  auto previous = sample.grant;
  --previous.seq;
  previous.expires_ms = 1022;
  ASSERT_TRUE(grants.observe(previous, 12, 1001));
  ctx.moving = true;
  for (auto seq : {previous.seq - 1, previous.seq}) {
    auto old = sample;
    old.grant.seq = seq;
    EXPECT_FALSE(early.hold(old, grants, ctx));
  }
  ASSERT_TRUE(early.hold(sample, grants, ctx));
  EXPECT_EQ(grants.last_observed_seq(), previous.seq);
  ctx.now_ms = previous.expires_ms;
  EXPECT_FALSE(grants.live(ctx.now_ms));
  EXPECT_FALSE(grants.observe(sample.grant, 12, ctx.now_ms));
  early.clear();
  EXPECT_FALSE(early.hold(sample, grants, ctx));
  EXPECT_FALSE(early.pending());
}

TEST_F(EarlyJointTest, RejectsInvalidInputWithoutSavingOrAdvancingAuthority) {
  for (int fault = 0; fault < 12; ++fault) {
    SCOPED_TRACE(fault);
    auto s = sample;
    auto c = ctx;
    switch (fault) {
      case 0: ++s.grant.run_id; break;
      case 1: ++s.grant.generation; break;
      case 2: s.grant.active = false; break;
      case 3: s.grant.issued_ms = c.now_ms + 1; break;
      case 4: s.grant.expires_ms = c.now_ms; break;
      case 5: s.sampled_ms = s.grant.issued_ms - 1; break;
      case 6: s.sampled_ms = c.now_ms + 1; break;
      case 7: c.feedback_ok = false; break;
      case 8: c.beacon.reset(); break;
      case 9: s.command.targets.position[0] = .301f; break;
      case 10: s.command.targets.position[0] = .2006f;
               s.command.targets.position[1] = 1.06855f; break;
      case 11: c.moving = true; break;  // No live previous grant.
    }
    EXPECT_FALSE(early.hold(s, grants, c));
    EXPECT_FALSE(early.pending());
    EXPECT_EQ(grants.last_observed_seq(), 0u);
  }
}

TEST_F(EarlyJointTest, DuplicateOrReplacementCancelsTheOnlyPendingReply) {
  for (int offset : {0, 1}) {
    ASSERT_TRUE(early.hold(sample, grants, ctx));
    auto next = sample;
    next.grant.seq += offset;
    EXPECT_FALSE(early.hold(next, grants, ctx));
    EXPECT_FALSE(early.pending());
    EXPECT_FALSE(early.take(sample.grant, ctx.now_ms));
  }
}

TEST_F(EarlyJointTest, ChangedGrantAndExplicitStopCannotLeaveAnExecutableReply) {
  for (int fault = 0; fault < 6; ++fault) {
    ASSERT_TRUE(early.hold(sample, grants, ctx));
    auto m = sample.grant;
    switch (fault) {
      case 0: ++m.seq; break;
      case 1: ++m.generation; break;
      case 2: --m.expires_ms; break;
      case 3: m.twist.linear.x = .1; break;
      case 4: m.mode = Motion::TELEOP; break;
      case 5: m.active = false; m.mode = Motion::NONE; break;
    }
    EXPECT_FALSE(early.take(m, ctx.now_ms + 1));
    EXPECT_FALSE(early.take(sample.grant, ctx.now_ms + 2));
    EXPECT_FALSE(early.pending());
  }
  ASSERT_TRUE(early.hold(sample, grants, ctx));
  early.clear();  // STOP or rebind.
  EXPECT_FALSE(early.pending());
  EXPECT_FALSE(early.take(sample.grant, ctx.now_ms + 1));
}

}  // namespace
}  // namespace hn_device
