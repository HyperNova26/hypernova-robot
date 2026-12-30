// SPDX-License-Identifier: Apache-2.0
#include "hn_motion_guard/model.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace hn_motion_guard {
namespace {
using S = Source;

// Different origins make accidental comparisons between the two clocks visible.
struct Feed {
  Inputs in;
  Time sim = 1'000 * ms;
  Time now = 70'000 * ms;

  Feed() {
    in.link_connected = in.device_ok = in.locomotion_ok = true;
    in.tracking = in.map_transform = true;
    in.clock(sim, now);
    step();
  }

  void step(Time dt = 100 * ms, S omit = S::Count, double vx = 0, double vy = 0, double wz = 0) {
    sim += dt;
    now += dt;
    in.clock(sim, now);
    for (auto s : {S::Device, S::Locomotion, S::Localization, S::LidarPose,
                   S::BodyTF, S::PosePair, S::Scan, S::Battery}) {
      if (s != omit) in.record(s, sim, now);
    }
    if (omit != S::Odom) in.odometry(sim, now, true, vx, vy, wz);
  }

  void settle() {
    for (int i = 0; i < 5; ++i) step();
  }

  Decision assess(const Decision & previous = {}) const { return evaluate(previous, in, now); }
};

void expect_blocked(const Decision & d, const std::string & reason) {
  EXPECT_EQ(d.reason, reason);
  EXPECT_FALSE(d.auto_eligible);
  EXPECT_FALSE(d.teleop_eligible);
  EXPECT_FALSE(d.resume_eligible);
  EXPECT_EQ(d.velocity, (std::array<double, 3>{}));
}

TEST(Model, StartupRequiresAdvancingClockAndFreshLocomotion) {
  Inputs in;
  EXPECT_FALSE(in.record(S::Device, 0, 0));
  expect_blocked(evaluate({}, in, 0), "CLOCK_MISSING");
  in.clock(0, 0);
  expect_blocked(evaluate({}, in, 0), "CLOCK_STARTING");
  in.clock(20 * ms, 20 * ms);
  expect_blocked(evaluate({}, in, 20 * ms), "DEVICE_MISSING");
  in.link_connected = in.device_ok = in.locomotion_ok = true;
  in.record(S::Device, 20 * ms, 20 * ms);
  in.record(S::Locomotion, 0, 20 * ms);
  expect_blocked(evaluate({}, in, 20 * ms), "LOCOMOTION_STARTING");
}

TEST(Model, ReplayingHealthyInputsIsPureAndNeverForwardsVelocity) {
  Feed f;
  f.settle();
  Decision previous;
  previous.velocity = {1.0, -1.0, 0.3};
  for (int i = 0; i < 2; ++i) {
    const auto d = f.assess(previous);
    EXPECT_EQ(d.reason, "READY");
    EXPECT_TRUE(d.auto_eligible && d.teleop_eligible && d.stop_confirmed);
    EXPECT_FALSE(d.held || d.resume_eligible);
    EXPECT_EQ(d.velocity, (std::array<double, 3>{}));
  }
  EXPECT_EQ(previous.velocity[0], 1.0);
}

TEST(Model, EachSourceExpiresAtItsExactDeadline) {
  for (auto s : {S::Device, S::Locomotion, S::Localization, S::LidarPose, S::BodyTF,
                 S::PosePair, S::Odom, S::Scan, S::Battery}) {
    SCOPED_TRACE(name(s));
    Feed f;
    const auto prior = f.assess();
    const Time limit = (s == S::Odom ? 200 : s == S::Battery ? 3000 : 300) * ms;
    for (Time t = 100 * ms; t < limit; t += 100 * ms) f.step(100 * ms, s);
    f.step(100 * ms - 1, s);
    ASSERT_EQ(f.assess(prior).reason, "READY");
    f.step(1, s);
    const auto d = f.assess(prior);
    expect_blocked(d, std::string(name(s)) + "_STALE");
    EXPECT_TRUE(d.held);
  }
}

TEST(Model, MeasurementAgeAndReceiveAgeExpireIndependently) {
  Feed f;
  f.in.clock(f.sim + 200 * ms, f.now + ms);
  EXPECT_EQ(f.in.quality(S::Odom, f.now + ms), Quality::Stale);
  EXPECT_EQ(f.in.quality(S::Scan, f.now + ms), Quality::Current);
  Feed slow;
  slow.in.clock(slow.sim + ms, slow.now + 200 * ms);
  EXPECT_EQ(slow.in.quality(S::Odom, slow.now + 200 * ms), Quality::Stale);
  EXPECT_EQ(slow.in.quality(S::Clock, slow.now + 200 * ms - 1), Quality::Invalid);
}

TEST(Model, FrozenClockCannotBeKeptAliveByRepeatedTicks) {
  Feed f;
  f.settle();
  const auto prior = f.assess();
  f.in.clock(f.sim, f.now + 299 * ms);
  EXPECT_EQ(f.in.quality(S::Clock, f.now + 300 * ms - 1), Quality::Current);
  f.now += 300 * ms;
  const auto paused = f.assess(prior);
  expect_blocked(paused, "CLOCK_STALE");
  EXPECT_FALSE(paused.stop_confirmed);
  f.in.clock(++f.sim, f.now);
  expect_blocked(f.assess(paused), "CLOCK_STARTING");
  EXPECT_EQ(f.in.quality(S::Device, f.now), Quality::Missing);
}

TEST(Model, ClockRewindDiscardsPreviousEpochAndDwell) {
  Feed f;
  f.settle();
  const auto prior = f.assess();
  f.sim = 0;
  f.in.clock(f.sim, ++f.now);
  const auto rewind = f.assess(prior);
  expect_blocked(rewind, "CLOCK_REWOUND");
  EXPECT_FALSE(rewind.stop_confirmed);
  EXPECT_FALSE(f.in.record(S::Device, 1'600 * ms, f.now));
  f.step();
  expect_blocked(f.assess(rewind), "HELD");
}

TEST(Model, OldLocomotionHeartbeatCannotRenewMeasurementOrClearFault) {
  Feed f;
  const auto stamped = f.sim;
  const auto received = f.now;
  for (int i = 0; i < 3; ++i) {
    f.step(100 * ms, S::Locomotion);
    EXPECT_FALSE(f.in.record(S::Locomotion, stamped, f.now));
  }
  EXPECT_EQ(f.in.at(S::Locomotion).received, received);
  expect_blocked(f.assess(), "LOCOMOTION_STALE");
  f.step();
  EXPECT_FALSE(f.in.record(S::Locomotion, f.sim, f.now, false));
  EXPECT_FALSE(f.in.record(S::Locomotion, f.sim, f.now, true));
  expect_blocked(f.assess(), "LOCOMOTION_INVALID");
}

TEST(Model, ReorderedOrTooFarAheadSamplesAreRejected) {
  Feed f;
  EXPECT_FALSE(f.in.record(S::Scan, f.sim - 1, f.now));
  expect_blocked(f.assess(), "SCAN_INVALID");
  EXPECT_TRUE(f.in.record(S::Scan, f.sim + 50 * ms, f.now));
  EXPECT_EQ(f.assess().reason, "READY");
  EXPECT_FALSE(f.in.record(S::Scan, f.sim + 50 * ms + 1, f.now));
  expect_blocked(f.assess(), "SCAN_INVALID");
}

TEST(Model, StopNeedsHalfASecondOfSamplesNotJustElapsedTime) {
  Feed f;
  for (int i = 0; i < 4; ++i) f.step();
  f.step(100 * ms - 1);
  EXPECT_FALSE(evaluate({}, f.in, f.now + 20 * ms).stop_confirmed);
  f.step(1);
  ASSERT_TRUE(f.assess().stop_confirmed);
  f.step(200 * ms, S::Odom);
  EXPECT_FALSE(f.assess().stop_confirmed);
}

TEST(Model, HorizontalNormAndAbsoluteYawRateUseStrictLimits) {
  const auto stopped = [](double vx, double vy, double wz) {
    Feed f;
    f.settle();
    f.step(20 * ms, S::Count, vx, vy, wz);
    return f.assess().stop_confirmed;
  };
  EXPECT_TRUE(stopped(0.019, 0, -0.049));
  EXPECT_FALSE(stopped(0.02, 0, 0));
  EXPECT_FALSE(stopped(0, -0.02, 0));
  EXPECT_FALSE(stopped(0.015, 0.015, 0));
  EXPECT_FALSE(stopped(0, 0, -0.05));
  EXPECT_FALSE(stopped(0, 0, 0.05));
}

TEST(Model, NonFiniteVelocityInvalidatesOdometryAndResetsDwell) {
  Feed f;
  f.settle();
  f.step(ms, S::Count, std::numeric_limits<double>::quiet_NaN());
  expect_blocked(f.assess(), "ODOM_INVALID");
  EXPECT_FALSE(f.assess().stop_confirmed);
  f.step(ms, S::Count, 0, 0, std::numeric_limits<double>::infinity());
  expect_blocked(f.assess(), "ODOM_INVALID");
  f.step();
  EXPECT_FALSE(f.assess().stop_confirmed);
}

TEST(Model, OdometryGapResetsDwellOnEitherClock) {
  for (bool slow_sim : {false, true}) {
    Feed f;
    f.settle();
    f.sim += slow_sim ? ms : 200 * ms;
    f.now += slow_sim ? 200 * ms : ms;
    f.in.clock(f.sim, f.now);
    ASSERT_TRUE(f.in.odometry(f.sim, f.now, true, 0, 0, 0));
    EXPECT_FALSE(f.assess().stop_confirmed);
  }
}

TEST(Model, LinkLossMotorFaultAndUnsafeGaitBlockBothModes) {
  Feed f;
  f.in.link_connected = false;
  expect_blocked(f.assess(), "MCU_DISCONNECTED");
  f.in.link_connected = true;
  f.in.device_ok = false;
  expect_blocked(f.assess(), "DEVICE_FAULT");
  f.in.device_ok = true;
  f.in.locomotion_ok = false;
  expect_blocked(f.assess(), "LOCOMOTION_UNSAFE");
}

TEST(Model, LocalizationAndMapTransformAreBothRequired) {
  Feed f;
  f.in.tracking = false;
  expect_blocked(f.assess(), "LOCALIZATION_LOST");
  f.in.tracking = true;
  f.in.map_transform = false;
  expect_blocked(f.assess(), "MAP_TF_MISSING");
}

TEST(Model, PoseMismatchHoldsEvenAfterAnAlignedSample) {
  Feed f;
  f.settle();
  const auto ready = f.assess();
  f.step(20 * ms, S::PosePair);
  ASSERT_TRUE(f.in.record(S::PosePair, f.sim, f.now, false));
  const auto blocked = f.assess(ready);
  expect_blocked(blocked, "LOCALIZATION_MISMATCH");
  ASSERT_TRUE(blocked.held);
  f.step();
  const auto recovered = f.assess(blocked);
  EXPECT_TRUE(recovered.held && recovered.resume_eligible);
  EXPECT_FALSE(recovered.auto_eligible || recovered.teleop_eligible);
}

TEST(Model, RecoveryRequiresConfirmedStopAndDoesNotAuthorizeMotion) {
  Feed f;
  f.settle();
  const auto ready = f.assess();
  f.in.tracking = false;
  const auto lost = f.assess(ready);
  ASSERT_TRUE(lost.held);
  f.in.tracking = true;
  f.step(20 * ms, S::Count, 0.06);
  const auto moving = f.assess(lost);
  expect_blocked(moving, "HELD");
  EXPECT_FALSE(moving.stop_confirmed);
  f.step();
  f.settle();
  const auto recovered = f.assess(moving);
  EXPECT_EQ(recovered.reason, "HELD");
  EXPECT_TRUE(recovered.held && recovered.stop_confirmed && recovered.resume_eligible);
  EXPECT_FALSE(recovered.auto_eligible || recovered.teleop_eligible);
}

TEST(Model, EstopSurvivesSilenceRewindAndAFalseReport) {
  Feed f;
  f.settle();
  const auto ready = f.assess();
  f.in.estop = true;
  auto stopped = f.assess(ready);
  expect_blocked(stopped, "ESTOP");
  EXPECT_TRUE(stopped.held);
  f.now += 3'000 * ms;
  stopped = f.assess(stopped);
  expect_blocked(stopped, "ESTOP");
  f.sim = 0;
  f.in.clock(f.sim, f.now);
  stopped = f.assess(stopped);
  expect_blocked(stopped, "ESTOP");
  f.in.estop = false;
  f.step();
  f.settle();
  expect_blocked(f.assess(stopped), "ESTOP");
}

}  // namespace
}  // namespace hn_motion_guard
