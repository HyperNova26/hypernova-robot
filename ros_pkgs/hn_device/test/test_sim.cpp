// SPDX-License-Identifier: Apache-2.0
#include "hn_device/sim.hpp"

#include <gtest/gtest.h>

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

}  // namespace
}  // namespace hn_device
