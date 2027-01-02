// SPDX-License-Identifier: Apache-2.0
#include "hn_device/authority.hpp"
#include "hn_device/grants.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace hn_device {
namespace {
constexpr std::uint32_t run = 37;
constexpr std::uint64_t start = 10000;

Request input(std::uint8_t kind, std::uint64_t issued = start, std::uint32_t seq = 1,
              std::uint32_t generation = 1) {
  Request r;
  r.run_id = run;
  r.generation = generation;
  r.seq = seq;
  r.issued_ms = issued;
  r.kind = kind;
  r.deadman = true;
  r.twist.linear.x = kind == Request::TELEOP ? -0.4 : 0.6;
  return r;
}

void idle(const Motion & m, const std::string & reason) {
  EXPECT_FALSE(m.active);
  EXPECT_EQ(m.twist, geometry_msgs::msg::Twist{});
  EXPECT_EQ(m.expires_ms, m.issued_ms);
  EXPECT_EQ(m.reason, reason);
}

struct Guard : testing::Test {
  Authority guard{run};

  void acquire(std::uint8_t kind = Request::ACQUIRE_AUTO, std::uint64_t t = start,
               std::uint32_t generation = 1) {
    guard.health(true, true, t);
    guard.request(input(kind, t, 1, generation), t);
  }

  void feed(std::uint64_t t = start, std::uint32_t seq = 1, std::uint32_t generation = 1) {
    for (auto kind : {Request::APP, Request::PERMIT, Request::NAV})
      guard.request(input(kind, t, seq, generation), t);
  }

  void automatic() {
    acquire();
    feed();
    ASSERT_TRUE(guard.tick(start).active);
  }

  void button(bool down, std::uint32_t seq, std::uint64_t t,
              std::uint32_t generation = 1) {
    auto r = input(Request::TELEOP, t, seq, generation);
    r.deadman = down;
    guard.request(r, t);
  }
};

TEST_F(Guard, AcquisitionRequiresRunFreshHealthMeasuredStopAndANewGeneration) {
  auto m = guard.tick(start);
  idle(m, "NO_OWNER");
  EXPECT_EQ(m.mode, Motion::NONE);
  EXPECT_EQ(m.generation, 0u);
  EXPECT_EQ(m.run_id, run);
  EXPECT_GT(m.seq, 0u);
  const auto request = input(Request::ACQUIRE_AUTO);
  guard.request(request, start);
  guard.health(false, true, start);
  guard.request(request, start);
  guard.health(true, false, start);
  guard.request(request, start);
  guard.health(true, true, start);
  auto foreign = request;
  ++foreign.run_id;
  guard.request(foreign, start);
  guard.request(input(Request::ACQUIRE_AUTO, start, 1, 0), start);
  guard.request(input(Request::ACQUIRE_AUTO, start, 0), start);
  guard.request(input(Request::ACQUIRE_AUTO, start + 1), start);
  guard.request(input(Request::ACQUIRE_AUTO, start - 200), start);
  guard.request(request, start + 120);
  feed(start + 120);
  idle(guard.tick(start + 120), "NO_OWNER");
  acquire(Request::ACQUIRE_AUTO, start + 121);
  const auto pending = guard.tick(start + 121);
  idle(pending, "WAIT_APP");
  EXPECT_EQ(pending.generation, 1u);
  EXPECT_EQ(pending.mode, Motion::AUTO);
  EXPECT_GT(pending.seq, m.seq);
}

TEST_F(Guard, AutoNeedsAllThreeIndependentStreamsAfterAcquisition) {
  feed();
  acquire();
  guard.request(input(Request::APP, start - 1, 50), start);
  idle(guard.tick(start), "WAIT_APP");
  guard.request(input(Request::APP, start, 20), start);
  idle(guard.tick(start), "WAIT_PERMIT");
  guard.request(input(Request::PERMIT, start, 10), start);
  idle(guard.tick(start), "WAIT_NAV");
  auto nav = input(Request::NAV);
  nav.twist.linear.y = 0.8;
  nav.twist.angular.z = -1.5;
  guard.request(nav, start);
  const auto m = guard.tick(start);
  ASSERT_TRUE(m.active);
  EXPECT_EQ(m.reason, "ACTIVE");
  EXPECT_EQ(m.mode, Motion::AUTO);
  EXPECT_EQ(m.twist, nav.twist);
  EXPECT_EQ(m.expires_ms, start + 80);
}

TEST_F(Guard, CompetitorsDuplicatesAndOutOfOrderPacketsCannotReplaceTheWinner) {
  automatic();
  const auto t = start + 10;
  auto nav = input(Request::NAV, t, 3);
  nav.twist.linear.x = 0.3;
  guard.request(nav, t);
  guard.request(input(Request::ACQUIRE_TELEOP, t, 1, 2), t);
  guard.request(input(Request::TELEOP, t + 1, 50), t);
  guard.request(input(Request::NAV, t, 4, 2), t);
  guard.request(input(Request::NAV, t, 3), t);
  guard.request(input(Request::NAV, t, 2), t);
  guard.request(input(Request::NAV, t - 1, 4), t);
  auto foreign = input(Request::STOP, t);
  ++foreign.run_id;
  guard.request(foreign, t);
  const auto m = guard.tick(t);
  ASSERT_TRUE(m.active);
  EXPECT_EQ(m.mode, Motion::AUTO);
  EXPECT_EQ(m.generation, 1u);
  EXPECT_EQ(m.twist, nav.twist);
}

TEST_F(Guard, StopRevokesImmediatelyAndRecoveryNeedsFreshStopAndAcquisition) {
  automatic();
  const auto t = start + 10;
  guard.request(input(Request::STOP, 0, 0, 0), t);
  guard.request(input(Request::ACQUIRE_AUTO, t, 1, 2), t);
  feed(t, 2);
  const auto stopped = guard.tick(t);
  idle(stopped, "STOP");
  EXPECT_EQ(stopped.mode, Motion::NONE);
  guard.health(true, true, t);
  guard.request(input(Request::ACQUIRE_AUTO, t, 3, 1), t);
  guard.request(input(Request::ACQUIRE_AUTO, t - 1, 1, 2), t);
  idle(guard.tick(t), "STOP");
  guard.request(input(Request::ACQUIRE_AUTO, t, 1, 2), t);
  feed(t, 4, 1);
  idle(guard.tick(t), "WAIT_APP");
  feed(t, 1, 2);
  const auto resumed = guard.tick(t);
  ASSERT_TRUE(resumed.active);
  EXPECT_EQ(resumed.generation, 2u);
  EXPECT_GT(resumed.seq, stopped.seq);
}

TEST_F(Guard, TeleopRequiresReleaseAndNewPressInEachGeneration) {
  acquire(Request::ACQUIRE_TELEOP);
  guard.request(input(Request::APP), start);
  button(true, 1, start);
  idle(guard.tick(start), "WAIT_RELEASE");
  button(false, 2, start + 1);
  button(true, 2, start + 1);
  idle(guard.tick(start + 1), "WAIT_TELEOP");
  button(true, 3, start + 2);
  guard.request(input(Request::NAV, start + 2, 99), start + 2);
  auto motion = guard.tick(start + 2);
  ASSERT_TRUE(motion.active);
  EXPECT_EQ(motion.mode, Motion::TELEOP);
  EXPECT_DOUBLE_EQ(motion.twist.linear.x, -0.4);
  button(false, 4, start + 3);
  button(true, 5, start + 3);
  idle(guard.tick(start + 3), "DEADMAN_RELEASED");
  acquire(Request::ACQUIRE_TELEOP, start + 4, 1);
  idle(guard.tick(start + 4), "DEADMAN_RELEASED");
  acquire(Request::ACQUIRE_TELEOP, start + 5, 2);
  guard.request(input(Request::APP, start + 5, 1, 2), start + 5);
  button(true, 1, start + 5, 2);
  idle(guard.tick(start + 5), "WAIT_RELEASE");
}

TEST_F(Guard, CandidateLifetimeStartsAtIssueAndRetriesCannotKeepItAlive) {
  acquire();
  guard.health(true, true, start + 100);
  feed(start + 100);
  // A later sequence but an older timestamp must not move the deadline.
  guard.request(input(Request::NAV, start + 99, 2), start + 100);
  ASSERT_TRUE(guard.tick(start + 100).active);
  guard.health(true, false, start + 200);
  guard.request(input(Request::NAV, start + 290, 1), start + 290);
  const auto last = guard.tick(start + 299);
  EXPECT_TRUE(last.active);
  EXPECT_EQ(last.expires_ms, start + 300);
  feed(start + 300, 2);
  idle(guard.tick(start + 300), "NAV_EXPIRED");
}

TEST_F(Guard, DelayedTeleopExpiresAtOriginalTimestampAndStaysBlocked) {
  acquire(Request::ACQUIRE_TELEOP);
  guard.request(input(Request::APP), start);
  button(false, 1, start);
  guard.health(true, true, start + 100);
  guard.request(input(Request::TELEOP, start, 2), start + 110);
  const auto last = guard.tick(start + 199);
  ASSERT_TRUE(last.active);
  EXPECT_EQ(last.expires_ms, start + 200);
  button(true, 3, start + 200);
  idle(guard.tick(start + 200), "TELEOP_EXPIRED");
}

TEST_F(Guard, PermitBoundaryDominatesRefreshedCandidateAndHeartbeat) {
  automatic();
  for (auto i : {1u, 2u}) {
    const auto t = start + i * 100;
    guard.health(true, false, t);
    guard.request(input(Request::NAV, t, 1 + i), t);
    guard.request(input(Request::APP, t, 1 + i), t);
  }
  const auto last = guard.tick(start + 299);
  ASSERT_TRUE(last.active);
  EXPECT_EQ(last.expires_ms, start + 300);
  guard.request(input(Request::PERMIT, start + 300, 2), start + 300);
  idle(guard.tick(start + 300), "PERMIT_EXPIRED");
}

TEST_F(Guard, AppExpiryBeforeFirstOutputRetiresBothOwnersEvenWithoutATimerTick) {
  for (const auto mode : {Request::ACQUIRE_TELEOP, Request::ACQUIRE_AUTO}) {
    for (const bool initial_heartbeat : {false, true}) {
      Authority pending(run);
      pending.health(true, true, start);
      pending.request(input(mode), start);
      if (initial_heartbeat) pending.request(input(Request::APP), start);
      auto release = input(Request::TELEOP);
      release.deadman = false;
      pending.request(release, start);
      for (unsigned dt = 100; dt <= 1400; dt += 100)
        pending.health(true, false, start + dt);
      ASSERT_TRUE(pending.owned());
      ASSERT_FALSE(pending.tick(start + 1499).active);
      const auto expired = start + 1500;
      for (const auto kind : {Request::APP, Request::PERMIT, Request::NAV, Request::TELEOP})
        pending.request(input(kind, expired, 2), expired);
      idle(pending.tick(expired), "APP_EXPIRED");
      EXPECT_FALSE(pending.owned());
      pending.request(input(mode, expired, 3, 2), expired);
      EXPECT_FALSE(pending.owned());  // New generation alone does not prove a stop.
      pending.health(true, true, expired + 1);
      pending.request(input(mode, expired + 1, 4, 1), expired + 1);
      EXPECT_FALSE(pending.owned());
      pending.request(input(mode, expired + 1, 5, 2), expired + 1);
      ASSERT_TRUE(pending.owned());
      if (mode == Request::ACQUIRE_TELEOP) {
        pending.request(input(Request::APP, expired + 1, 6, 2), expired + 1);
        pending.request(input(Request::TELEOP, expired + 1, 7, 2), expired + 1);
        idle(pending.tick(expired + 1), "WAIT_RELEASE");
      }
    }
  }
}

TEST_F(Guard, EachReceivedLeaseExpiresWhileWaitingForTheFirstAppHeartbeat) {
  for (const auto kind : {Request::PERMIT, Request::NAV, Request::TELEOP}) {
    SCOPED_TRACE(static_cast<unsigned>(kind));
    const bool manual = kind == Request::TELEOP;
    Authority pending(run);
    pending.health(true, true, start);
    pending.request(input(manual ? Request::ACQUIRE_TELEOP : Request::ACQUIRE_AUTO), start);
    if (manual) {
      auto release = input(Request::TELEOP);
      release.deadman = false;
      pending.request(release, start);
    }
    pending.request(input(kind, start, 2), start);
    const auto deadline = start + (kind == Request::PERMIT ? 300 : 200);
    for (auto t = start + 100; t < deadline; t += 100)
      pending.health(true, false, t);
    idle(pending.tick(deadline - 1), "WAIT_APP");
    ASSERT_TRUE(pending.owned());
    // Refresh the expired stream before another timer or health callback.
    pending.request(input(kind, deadline, 3), deadline);
    EXPECT_FALSE(pending.owned());
    for (const auto stream : {Request::APP, Request::PERMIT, Request::NAV, Request::TELEOP})
      pending.request(input(stream, deadline, 4), deadline);
    idle(pending.tick(deadline), manual ? "TELEOP_EXPIRED" :
      (kind == Request::NAV ? "NAV_EXPIRED" : "PERMIT_EXPIRED"));
    EXPECT_EQ(pending.velocity(), geometry_msgs::msg::Twist{});
    if (manual) {
      pending.health(true, true, deadline + 1);
      for (const auto stream : {Request::ACQUIRE_TELEOP, Request::APP, Request::TELEOP})
        pending.request(input(stream, deadline + 1, 5, 2), deadline + 1);
      idle(pending.tick(deadline + 1), "WAIT_RELEASE");
    }
  }
}

TEST_F(Guard, DeadmanReleaseAloneIsNotAMotionLease) {
  acquire(Request::ACQUIRE_TELEOP);
  guard.request(input(Request::APP), start);
  button(false, 1, start);
  for (unsigned dt = 100; dt <= 400; dt += 100) {
    guard.health(true, true, start + dt);
    idle(guard.tick(start + dt), "WAIT_TELEOP");
  }
  button(true, 2, start + 401);
  EXPECT_TRUE(guard.tick(start + 401).active);
}

TEST_F(Guard, AppDeadlineAppliesToBothSourcesEvenWithOtherStreamsAlive) {
  for (auto mode : {Request::ACQUIRE_AUTO, Request::ACQUIRE_TELEOP}) {
    const bool manual = mode == Request::ACQUIRE_TELEOP;
    const auto t0 = manual ? start + 2000 : start;
    const auto generation = manual ? 2u : 1u;
    acquire(mode, t0, generation);
    guard.request(input(Request::APP, t0, 1, generation), t0);
    if (manual) button(false, 1, t0, generation);
    for (unsigned i = 0; i <= 15; ++i) {
      const auto t = t0 + (i == 15 ? 1499 : 100 * i);
      guard.health(true, false, t);
      if (manual) {
        button(true, i + 2, t, generation);
      } else {
        guard.request(input(Request::PERMIT, t, i + 1, generation), t);
        guard.request(input(Request::NAV, t, i + 1, generation), t);
      }
      const auto m = guard.tick(t);
      ASSERT_TRUE(m.active);
      if (i == 15) {
        EXPECT_EQ(m.expires_ms, t0 + 1500);
      }
    }
    idle(guard.tick(t0 + 1500), "APP_EXPIRED");
  }
}

TEST_F(Guard, MissingHealthCannotBeHiddenByAnUpdateAtTheNextTick) {
  automatic();
  const auto last = guard.tick(start + 119);
  EXPECT_TRUE(last.active);
  EXPECT_EQ(last.expires_ms, start + 120);
  guard.health(true, true, start + 120);
  feed(start + 120, 2);
  idle(guard.tick(start + 120), "HEALTH_STALE");
}

TEST_F(Guard, UnsafeHealthAndExternalHoldsClearBufferedInputsBetweenTicks) {
  automatic();
  guard.health(false, false, start + 1);
  guard.health(true, true, start + 2);
  idle(guard.tick(start + 2), "HEALTH_UNSAFE");
  acquire(Request::ACQUIRE_AUTO, start + 3, 2);
  idle(guard.tick(start + 3), "WAIT_APP");
  feed(start + 3, 1, 2);
  ASSERT_TRUE(guard.tick(start + 3).active);
  guard.block("DEVICE_REBOOT");
  feed(start + 4, 2, 2);
  idle(guard.tick(start + 4), "DEVICE_REBOOT");
}

TEST_F(Guard, FutureMessagesClockRegressionAndOverflowFailClosed) {
  automatic();
  guard.request(input(Request::NAV, start + 1, 2), start);
  idle(guard.tick(start), "CLOCK_INVALID");
  acquire(Request::ACQUIRE_AUTO, start + 1, 2);
  feed(start + 1, 1, 2);
  ASSERT_TRUE(guard.tick(start + 1).active);
  idle(guard.tick(start), "CLOCK_INVALID");
  idle(guard.tick(std::numeric_limits<std::uint64_t>::max()), "CLOCK_INVALID");
}

TEST_F(Guard, RejectsNonPlanarNonFiniteAndOutOfEnvelopeMotionWithoutClipping) {
  const auto bad = [](auto change) {
    Authority a(run);
    a.health(true, true, start);
    for (auto kind : {Request::ACQUIRE_AUTO, Request::APP, Request::PERMIT})
      a.request(input(kind), start);
    auto r = input(Request::NAV);
    change(r.twist);
    a.request(r, start);
    idle(a.tick(start), "INVALID_TWIST");
    a.request(input(Request::NAV, start, 2), start);
    idle(a.tick(start), "INVALID_TWIST");
  };
  bad([](auto & v) { v.linear.y = 0.8001; });
  bad([](auto & v) { v.linear.z = 1e-9; });
  bad([](auto & v) { v.angular.x = 1e-9; });
  bad([](auto & v) { v.angular.y = 1e-9; });
  bad([](auto & v) { v.angular.z = -1.501; });
  bad([](auto & v) { v.angular.z = std::numeric_limits<double>::infinity(); });
  bad([](auto & v) { v.linear.x = std::numeric_limits<double>::quiet_NaN(); });
}

TEST_F(Guard, AssessmentDeadlineIncludesTransitAndCannotBeRenewedAcrossAGap) {
  guard.health(true, true, start - 110, start);
  guard.request(input(Request::ACQUIRE_AUTO), start);
  feed();
  const auto first = guard.tick(start);
  ASSERT_TRUE(first.active);
  EXPECT_EQ(first.expires_ms, start + 10);
  guard.health(true, true, start - 110, start + 9);
  EXPECT_TRUE(guard.active_at(start + 9));
  guard.health(true, true, start + 10, start + 10);
  EXPECT_FALSE(guard.active_at(start + 10));
  idle(guard.tick(start + 10), "HEALTH_STALE");
}

TEST_F(Guard, StopCannotUseAnOlderAssessmentForReacquisition) {
  automatic();
  guard.block("DEVICE_LOST", start + 10);
  guard.health(true, true, start + 9, start + 11);
  guard.request(input(Request::ACQUIRE_AUTO, start + 11, 1, 2), start + 11);
  EXPECT_FALSE(guard.owned());
  guard.health(true, true, start + 11, start + 12);
  guard.request(input(Request::ACQUIRE_AUTO, start + 12, 1, 2), start + 12);
  EXPECT_TRUE(guard.owned());
  guard.health(true, true, start + 10, start + 12);
  idle(guard.tick(start + 12), "HEALTH_STALE");
}

TEST_F(Guard, PollingAndDuplicateAssessmentsDoNotIssueOrSkipGrants) {
  acquire();
  feed();
  const auto first = guard.tick(start);
  for (int i = 0; i < 5; ++i) {
    guard.health(true, true, start, start);
    EXPECT_TRUE(guard.active_at(start));
  }
  const auto second = guard.tick(start + 20);
  EXPECT_TRUE(second.active);
  EXPECT_EQ(second.seq, first.seq + 1);
  auto invalid = input(Request::NAV, start + 21, 2);
  invalid.twist.angular.x = 0.1;
  guard.request(invalid, start + 21);
  EXPECT_FALSE(guard.owned());
  EXPECT_FALSE(guard.active_at(start + 21));
  idle(guard.tick(start + 21), "INVALID_TWIST");
}

JointSample reply(std::uint32_t seq, std::uint64_t when, std::uint32_t generation = 1) {
  JointSample s;
  auto & m = s.grant;
  m.run_id = run;
  m.generation = generation;
  m.seq = seq;
  m.issued_ms = s.sampled_ms = when;
  m.expires_ms = when + 80;
  m.active = true;
  m.mode = Motion::AUTO;
  m.twist.linear.x = 0.6;
  return s;
}

TEST(GrantHistory, OnlyAnExactObservedGrantCanBeConsumedAndOnlyOnce) {
  Grants grants;
  auto first = reply(1, start);
  auto second = reply(2, start + 20);
  EXPECT_FALSE(grants.consume(first, start));
  ASSERT_TRUE(grants.observe(first.grant, run, start));
  ASSERT_TRUE(grants.observe(second.grant, run, start + 20));
  auto fake = first;
  ++fake.grant.expires_ms;
  EXPECT_FALSE(grants.consume(fake, start + 21));
  fake.grant.seq = 999;
  EXPECT_FALSE(grants.consume(fake, start + 21));
  EXPECT_TRUE(grants.consume(first, start + 21));
  EXPECT_FALSE(grants.consume(first, start + 21));
  EXPECT_FALSE(grants.observe(first.grant, run, start + 21));
  EXPECT_TRUE(grants.consume(second, start + 21));
  EXPECT_FALSE(grants.consume(second, start + 21));
}

TEST(GrantHistory, NewGenerationAndWithdrawalDiscardOldReplies) {
  Grants grants;
  const auto old = reply(1, start);
  const auto fresh = reply(2, start + 1, 2);
  ASSERT_TRUE(grants.observe(old.grant, run, start));
  ASSERT_TRUE(grants.observe(fresh.grant, run, start + 1));
  EXPECT_FALSE(grants.consume(old, start + 1));
  EXPECT_FALSE(grants.observe(reply(3, start + 2, 1).grant, run, start + 2));
  grants.clear();
  EXPECT_FALSE(grants.consume(fresh, start + 2));
  EXPECT_FALSE(grants.observe(reply(4, start + 3, 2).grant, run, start + 3));
  EXPECT_TRUE(grants.observe(reply(5, start + 4, 3).grant, run, start + 4));
}

TEST(GrantHistory, DifferentVelocityIncludingZeroInvalidatesPendingReplies) {
  Grants grants;
  const auto first = reply(1, start);
  auto second = reply(2, start + 20);
  second.grant.twist.angular.z = 0.3;
  auto stop = reply(3, start + 40);
  stop.grant.twist = geometry_msgs::msg::Twist{};
  ASSERT_TRUE(grants.observe(first.grant, run, start));
  ASSERT_TRUE(grants.observe(second.grant, run, start + 20));
  EXPECT_FALSE(grants.consume(first, start + 21));
  ASSERT_TRUE(grants.observe(stop.grant, run, start + 40));
  EXPECT_FALSE(grants.consume(second, start + 41));
  EXPECT_TRUE(grants.consume(stop, start + 41));
}

TEST(GrantHistory, RejectsSampleBeforeGrantInFutureOrAtExpiry) {
  Grants grants;
  auto s = reply(1, start);
  ASSERT_TRUE(grants.observe(s.grant, run, start));
  s.sampled_ms = start - 1;
  EXPECT_FALSE(grants.consume(s, start));
  s.sampled_ms = start + 1;
  EXPECT_FALSE(grants.consume(s, start));
  EXPECT_FALSE(grants.consume(s, start + 80));
}

TEST(GrantHistory, ANewerGrantCannotHideAMissedPolicyDeadline) {
  Grants grants;
  const auto first = reply(1, start);
  const auto later = reply(2, start + 60);
  ASSERT_TRUE(grants.observe(first.grant, run, start));
  grants.discard_pending();
  EXPECT_FALSE(grants.consume(first, start + 1));
  ASSERT_TRUE(grants.observe(later.grant, run, start + 60));
  EXPECT_TRUE(grants.live(start + 79));
  EXPECT_FALSE(grants.live(start + 80));
  EXPECT_FALSE(grants.consume(later, start + 81));
  EXPECT_FALSE(grants.observe(reply(3, start + 81).grant, run, start + 81));
}
}  // namespace
}  // namespace hn_device
