// SPDX-License-Identifier: Apache-2.0
#include "hn_device_protocol/telemetry.hpp"

#include <gtest/gtest.h>
#include <hn_receiver.h>

namespace hn_device_protocol {
namespace {
constexpr hn_identity session{HN_R7, HN_CONFIG_R7, 11, 22, 33};

hn_message message(std::uint8_t kind, std::uint32_t seq) {
  hn_message m{};
  m.identity = session;
  m.kind = kind;
  m.seq = seq;
  return m;
}

hn_message status(std::uint32_t seq, std::uint32_t tick,
                  std::uint32_t accepted = 0, std::uint32_t applied = 0) {
  auto m = message(HN_STATUS, seq);
  m.body.status = {};
  m.body.status.mcu_ms = tick;
  m.body.status.accepted = accepted;
  m.body.status.applied = applied;
  return m;
}

hn_message feedback(std::uint8_t leg, std::uint32_t seq = 1, std::uint32_t tick = 10) {
  auto m = message(HN_FB, seq);
  m.body.fb = {};
  m.part = leg;
  m.body.fb.mcu_ms = tick;
  m.body.fb.valid = 7;
  return m;
}

hn_message imu(std::uint32_t seq, std::uint32_t tick) {
  auto m = message(HN_IMU, seq);
  m.body.imu = {};
  m.body.imu.mcu_ms = tick;
  m.body.imu.valid = 1;
  return m;
}

hn_frame frame(const hn_message & m) {
  hn_frame f{};
  EXPECT_TRUE(hn_encode(&m, &f));
  return f;
}

class TelemetryTest : public ::testing::Test {
protected:
  Telemetry rx{profile(session.board), session};
};

TEST_F(TelemetryTest, EachExplicitInvalidBitOverridesAPreviousCompleteGroup) {
  EXPECT_FALSE(rx.invalid_axis());
  for (unsigned i = 0; i < HN_AXES; ++i) {
    SCOPED_TRACE(i);
    const auto seq = 1 + 4 * i;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      ASSERT_TRUE(rx.ingest(frame(feedback(leg, seq, seq)), seq));
      EXPECT_FALSE(rx.invalid_axis());  // normal successive fragment arrival
    }
    ASSERT_TRUE(rx.complete(seq, 60));
    for (unsigned offset : {1u, 2u}) {
      auto m = feedback(i / 3, seq + offset, seq + offset);
      m.body.fb.valid &= ~(1u << (i % 3));
      ASSERT_TRUE(rx.ingest(frame(m), seq + offset));
      EXPECT_EQ(rx.invalid_axis(), i);
      EXPECT_FALSE(rx.hazards().any());
      EXPECT_FALSE(rx.complete(seq + offset, 60));
    }
    ASSERT_TRUE(rx.ingest(frame(feedback(i / 3, seq + 3, seq + 3)), seq + 3));
    EXPECT_FALSE(rx.invalid_axis());
    EXPECT_FALSE(rx.complete(seq + 3, 60));
  }
}

TEST_F(TelemetryTest, NewerSameTickFeedbackCanOnlyWithdrawValidity) {
  for (unsigned leg = 0; leg < HN_LEGS; ++leg)
    ASSERT_TRUE(rx.ingest(frame(feedback(leg, 8, 25)), 100));
  ASSERT_TRUE(rx.complete(100, 20));
  auto lost = feedback(2, 9, 25);
  lost.body.fb.valid = 5;
  for (auto & axis : lost.body.fb.axes) axis.q_mrad = 700;
  EXPECT_FALSE(rx.ingest(frame(lost), 102));
  EXPECT_EQ(rx.invalid_axis(), 7u);
  EXPECT_FALSE(rx.complete(102, 20));
  const auto & leg = rx.legs()[2];
  EXPECT_TRUE(leg.joints[0].valid);
  EXPECT_FALSE(leg.joints[1].valid);
  EXPECT_TRUE(leg.joints[2].valid);
  for (const auto & joint : leg.joints) EXPECT_DOUBLE_EQ(joint.position, 0.);
  EXPECT_FALSE(rx.ingest(frame(feedback(2, 10, 25)), 103));
  EXPECT_FALSE(rx.ingest(frame(feedback(2, 9, 26)), 103));  // Cannot reuse the withdrawal.
  EXPECT_EQ(rx.invalid_axis(), 7u);
  EXPECT_EQ(leg.stamp.seq, 8u);
  EXPECT_EQ(leg.stamp.mcu_ms, 25u);
  EXPECT_EQ(leg.stamp.received_ms, 100u);
  EXPECT_FALSE(rx.fresh(leg.stamp, 120, 20));
  ASSERT_TRUE(rx.ingest(frame(feedback(2, 11, 26)), 104));
  EXPECT_FALSE(rx.invalid_axis());
}

TEST_F(TelemetryTest, ForeignOrStaleInvalidationsDoNotWithdrawCurrentFeedback) {
  for (unsigned leg = 0; leg < HN_LEGS; ++leg)
    ASSERT_TRUE(rx.ingest(frame(feedback(leg, 8, 25)), 100));
  auto foreign = feedback(1, 9, 25);
  ++foreign.identity.generation;
  for (auto m : {feedback(1, 7, 25), feedback(1, 8, 25), feedback(1, 9, 24), foreign}) {
    m.body.fb.valid = 0;
    EXPECT_FALSE(rx.ingest(frame(m), 101));
    EXPECT_FALSE(rx.invalid_axis());
    EXPECT_TRUE(rx.complete(101, 20));
  }
}

TEST_F(TelemetryTest, DistinguishesFalseZeroAndUnknownForEveryStatusSignal) {
  EXPECT_FALSE(rx.beacon().has_value());
  auto m = status(1, 10);
  auto & s = m.body.status;
  s.valid = HN_ESTOP | HN_CONTACTOR | HN_DOCKED | HN_CHARGING | HN_VMOT | HN_BATTERY;
  s.flags = HN_ESTOP | HN_CHARGING;
  s.bus_mv = 48321;
  s.battery_permille = 753;
  ASSERT_TRUE(rx.ingest(frame(m), 1000));
  const auto & observed = rx.status();
  EXPECT_EQ(observed.estop, true);
  EXPECT_EQ(observed.contactor, false);
  EXPECT_EQ(observed.docked, false);
  EXPECT_EQ(observed.charging, true);
  ASSERT_TRUE(observed.bus_volts && observed.battery_fraction);
  EXPECT_DOUBLE_EQ(*observed.bus_volts, 48.321);
  EXPECT_DOUBLE_EQ(*observed.battery_fraction, 0.753);

  ++m.seq;
  ++s.mcu_ms;
  s.flags = HN_CONTACTOR | HN_DOCKED;
  s.bus_mv = s.battery_permille = 0;
  ASSERT_TRUE(rx.ingest(frame(m), 1001));
  EXPECT_EQ(observed.estop, false);
  EXPECT_EQ(observed.contactor, true);
  EXPECT_EQ(observed.docked, true);
  EXPECT_EQ(observed.charging, false);
  EXPECT_EQ(observed.bus_volts, 0.0);
  EXPECT_EQ(observed.battery_fraction, 0.0);

  ++m.seq;
  ++s.mcu_ms;
  s.valid = HN_ESTOP | HN_DOCKED | HN_BATTERY;
  ASSERT_TRUE(rx.ingest(frame(m), 1002));
  EXPECT_EQ(observed.estop, false);
  EXPECT_FALSE(observed.contactor.has_value());
  EXPECT_EQ(observed.docked, true);
  EXPECT_FALSE(observed.charging.has_value());
  EXPECT_FALSE(observed.bus_volts.has_value());
  EXPECT_EQ(observed.battery_fraction, 0.0);

  ++m.seq;
  ++s.mcu_ms;
  s.valid = 0;  // Old bits remain set on the wire. No observation is valid now.
  ASSERT_TRUE(rx.ingest(frame(m), 1003));
  EXPECT_FALSE(observed.estop || observed.contactor || observed.docked || observed.charging);
  EXPECT_FALSE(observed.bus_volts || observed.battery_fraction);
}

TEST_F(TelemetryTest, AcknowledgementsAdvanceIndependentlyOfStatusAndHostHeartbeats) {
  ASSERT_TRUE(rx.ingest(frame(status(1, 50, 23, 19)), 1000));
  const auto beacon = rx.beacon();
  ASSERT_TRUE(beacon);
  EXPECT_TRUE(hn_same_identity(beacon->identity, session));
  EXPECT_EQ(beacon->mcu_ms, 50u);
  EXPECT_EQ(beacon->received_ms, 1000u);
  auto rejected = status(2, 60, 23, 19);
  rejected.body.status.rejection = HN_DEADLINE;
  rejected.body.status.fault_bits = 0x80000004u;
  ASSERT_TRUE(rx.ingest(frame(rejected), 1010));
  EXPECT_EQ(rx.status().accepted, 23u);
  EXPECT_EQ(rx.status().applied, 19u);
  EXPECT_EQ(rx.status().rejection, HN_DEADLINE);
  EXPECT_EQ(rx.status().faults, 0x80000004u);
  EXPECT_FALSE(rx.ingest(frame(message(HN_HOST_HB, 500)), 1011));
  EXPECT_FALSE(rx.ingest(frame(status(3, 70, 22, 19)), 1012));  // accepted regressed
  EXPECT_FALSE(rx.ingest(frame(status(3, 70, 24, 18)), 1013));  // applied regressed
  EXPECT_FALSE(rx.ingest(frame(status(3, 70, 24, 25)), 1014));  // applied before acceptance
  EXPECT_FALSE(rx.beacon());
  EXPECT_TRUE(rx.hazards().ack_conflict);
  EXPECT_EQ(rx.hazards().device_faults, 0x80000004u);
  EXPECT_EQ(rx.status().stamp.seq, 2u);
  EXPECT_EQ(rx.status().rejection, HN_DEADLINE);
  ASSERT_TRUE(rx.ingest(frame(status(3, 70, 23, 23)), 1020));
  EXPECT_EQ(rx.status().applied, 23u);
  EXPECT_EQ(rx.status().rejection, HN_OK);
  EXPECT_EQ(rx.status().faults, 0u);
}

TEST_F(TelemetryTest, ReplayedFramesAndFrozenMcuTimestampsCannotExtendFreshness) {
  ASSERT_TRUE(rx.ingest(frame(status(8, 100)), 5000));
  EXPECT_FALSE(rx.ingest(frame(status(8, 100)), 5010));
  EXPECT_FALSE(rx.ingest(frame(status(7, 110)), 5011));
  EXPECT_FALSE(rx.ingest(frame(status(9, 100)), 5012));
  EXPECT_FALSE(rx.ingest(frame(status(9, 99)), 5013));
  const auto & stamp = rx.status().stamp;
  EXPECT_FALSE(rx.fresh(stamp, 4999, 20));
  EXPECT_TRUE(rx.fresh(stamp, 5019, 20));
  EXPECT_FALSE(rx.fresh(stamp, 5020, 20));
  EXPECT_FALSE(rx.fresh(stamp, 5000, 0));
  EXPECT_FALSE(rx.fresh(rx.imu().stamp, 0, 20));
  ASSERT_TRUE(rx.ingest(frame(status(9, 101)), 5021));
  EXPECT_FALSE(rx.fresh(stamp, 5021, 20));  // MCU advanced just 1 ms in 21 host ms.
  EXPECT_TRUE(rx.fresh(stamp, 5021, 21));
}

TEST_F(TelemetryTest, QueuedOldSamplesCannotLookFreshUponArrival) {
  ASSERT_TRUE(rx.ingest(frame(status(1, 1000)), 7000));
  for (uint8_t leg = 0; leg < HN_LEGS; ++leg)
    ASSERT_TRUE(rx.ingest(frame(feedback(leg, 1, 100)), 7001));
  ASSERT_TRUE(rx.ingest(frame(imu(1, 100)), 7001));
  EXPECT_FALSE(rx.fresh(rx.imu().stamp, 7001, 20));
  EXPECT_FALSE(rx.complete(7001, 20));
  for (uint8_t leg = 0; leg < HN_LEGS; ++leg)
    ASSERT_TRUE(rx.ingest(frame(feedback(leg, 2, 1001)), 7002));
  EXPECT_TRUE(rx.complete(7002, 20));
  EXPECT_FALSE(rx.complete(7021, 20));
}

TEST_F(TelemetryTest, DangerLatchesEvenIfTheMeasurementCannotAdvance) {
  ASSERT_TRUE(rx.ingest(frame(status(1, 10, 2, 1)), 100));
  auto stop = status(2, 10, 2, 1);
  stop.body.status.valid = stop.body.status.flags = HN_ESTOP;
  EXPECT_FALSE(rx.ingest(frame(stop), 101));
  EXPECT_TRUE(rx.hazards().estop);
  EXPECT_FALSE(rx.beacon());
  auto conflict = status(3, 20, 1, 0);
  conflict.body.status.fault_bits = 0x42;
  EXPECT_FALSE(rx.ingest(frame(conflict), 110));
  EXPECT_EQ(rx.status().stamp.received_ms, 100u);
  EXPECT_TRUE(rx.hazards().ack_conflict);
  EXPECT_EQ(rx.hazards().device_faults, 0x42u);
  ASSERT_TRUE(rx.ingest(frame(status(4, 30, 2, 2)), 120));
  EXPECT_FALSE(rx.beacon());
  ASSERT_TRUE(rx.ingest(frame(feedback(1, 1, 30)), 120));
  auto fault = feedback(1, 2, 30);
  fault.body.fb.axes[2].fault = 0x12;
  EXPECT_FALSE(rx.ingest(frame(fault), 121));
  EXPECT_EQ(rx.hazards().joint_faults[5], 0x12);
}

TEST_F(TelemetryTest, ImuPreservesSignedSiAxesAndInvalidatesWithoutRefreshingOtherStreams) {
  auto m = imu(1, 10);
  auto & v = m.body.imu.values;
  v[0] = -981;
  v[1] = 23;
  v[2] = 101;
  v[3] = 1250;
  v[4] = -450;
  v[5] = -1;
  ASSERT_TRUE(rx.ingest(frame(m), 100));
  EXPECT_TRUE(rx.imu().valid);
  EXPECT_EQ(rx.imu().acceleration, (std::array<double, 3>{-9.81, 0.23, 1.01}));
  EXPECT_EQ(rx.imu().angular_velocity, (std::array<double, 3>{1.25, -0.45, -0.001}));
  EXPECT_FALSE(rx.ingest(frame(m), 110));
  EXPECT_EQ(rx.imu().stamp.received_ms, 100u);
  auto lost = imu(2, 11);
  lost.body.imu.valid = 0;
  ASSERT_TRUE(rx.ingest(frame(lost), 111));
  EXPECT_FALSE(rx.imu().valid);
  EXPECT_FALSE(rx.beacon());
  EXPECT_FALSE(rx.complete(111, 30));
}

TEST_F(TelemetryTest, APartialLegPreservesIndividualValidityAndFaults) {
  auto m = feedback(3);
  m.body.fb.valid = 5;
  m.body.fb.axes[0] = {-1234, 2345, -4567, -25, 0};
  m.body.fb.axes[1].fault = 0x8001;
  ASSERT_TRUE(rx.ingest(frame(m), 100));
  const auto & leg = rx.legs()[3];
  EXPECT_TRUE(leg.joints[0].valid);
  EXPECT_FALSE(leg.joints[1].valid);
  EXPECT_TRUE(leg.joints[2].valid);
  EXPECT_DOUBLE_EQ(leg.joints[0].position, -1.234);
  EXPECT_DOUBLE_EQ(leg.joints[0].velocity, 2.345);
  EXPECT_DOUBLE_EQ(leg.joints[0].effort, -4.567);
  EXPECT_DOUBLE_EQ(leg.joints[0].temperature, -2.5);
  EXPECT_EQ(leg.joints[1].fault, 0x8001u);
  EXPECT_FALSE(rx.fresh(rx.legs()[0].stamp, 100, 30));
  EXPECT_FALSE(rx.complete(100, 30));
}

TEST_F(TelemetryTest, AllLegsMustMatchBothCycleAndMcuTime) {
  for (std::uint8_t part : {3, 0, 2}) {
    ASSERT_TRUE(rx.ingest(frame(feedback(part)), 100));
    EXPECT_FALSE(rx.complete(100, 20));
  }
  ASSERT_TRUE(rx.ingest(frame(feedback(1)), 103));
  EXPECT_TRUE(rx.complete(119, 20));
  EXPECT_FALSE(rx.complete(120, 20));  // Oldest leg expired first.
  for (std::uint8_t part = 0; part < HN_LEGS; ++part)
    ASSERT_TRUE(rx.ingest(frame(feedback(part, part == 2 ? 3 : 2, 20)), 121));
  EXPECT_FALSE(rx.complete(121, 20));
  for (std::uint8_t part = 0; part < HN_LEGS; ++part)
    ASSERT_TRUE(rx.ingest(frame(feedback(part, 4, part == 1 ? 31 : 30)), 130));
  EXPECT_FALSE(rx.complete(130, 20));
  for (std::uint8_t part = 0; part < HN_LEGS; ++part)
    ASSERT_TRUE(rx.ingest(frame(feedback(part, 5, 40)), 140));
  EXPECT_TRUE(rx.complete(140, 20));
  EXPECT_FALSE(rx.ingest(frame(feedback(2, 4, 50)), 145));
  EXPECT_FALSE(rx.ingest(frame(feedback(2, 6, 40)), 146));
  EXPECT_EQ(rx.legs()[2].stamp.received_ms, 140u);
  ASSERT_TRUE(rx.ingest(frame(status(10, 60)), 158));
  EXPECT_FALSE(rx.complete(160, 20));  // A fresh status cannot renew joint feedback.
}

TEST_F(TelemetryTest, AHealthyStatusCannotHideAnyMissingOrFaultedJoint) {
  for (unsigned slot = 0; slot < HN_AXES; ++slot) {
    SCOPED_TRACE(slot);
    for (bool fault : {false, true}) {
      Telemetry data(profile(session.board), session);
      ASSERT_TRUE(data.ingest(frame(status(1, 10)), 100));
      for (std::uint8_t part = 0; part < HN_LEGS; ++part) {
        auto m = feedback(part);
        if (part == slot / 3) {
          if (fault) m.body.fb.axes[slot % 3].fault = 1;
          else m.body.fb.valid ^= 1u << (slot % 3);
        }
        ASSERT_TRUE(data.ingest(frame(m), 100));
      }
      EXPECT_FALSE(data.complete(100, 20));
    }
  }
}

TEST_F(TelemetryTest, WrongGenerationAndConfigurationCannotReplaceAnObservation) {
  ASSERT_TRUE(rx.ingest(frame(status(1, 10)), 100));
  auto m = status(2, 20);
  ++m.identity.generation;
  EXPECT_FALSE(rx.ingest(frame(m), 101));
  m.identity = session;
  ++m.identity.config;
  EXPECT_FALSE(rx.ingest(frame(m), 102));
  EXPECT_EQ(rx.status().stamp.received_ms, 100u);
  EXPECT_TRUE(rx.ingest(frame(status(2, 20)), 103));
}

TEST(TelemetryReset, BootChangeOrHostTimeRollbackClearsEveryObservationAndEndsSession) {
  for (int cause = 0; cause < 3; ++cause) {
    SCOPED_TRACE(cause);
    Telemetry rx(profile(session.board), session);
    ASSERT_TRUE(rx.ingest(frame(status(1, 10)), 100));
    ASSERT_TRUE(rx.ingest(frame(imu(1, 10)), 100));
    for (std::uint8_t part = 0; part < HN_LEGS; ++part)
      ASSERT_TRUE(rx.ingest(frame(feedback(part)), 100));
    ASSERT_TRUE(rx.complete(100, 20));
    auto m = status(2, 20);
    if (cause == 0) ++m.identity.host_boot;
    if (cause == 1) ++m.identity.mcu_boot;
    EXPECT_FALSE(rx.ingest(frame(m), cause == 2 ? 99 : 101));
    EXPECT_FALSE(rx.beacon());
    EXPECT_EQ(rx.status().stamp.seq, 0u);
    EXPECT_FALSE(rx.imu().valid);
    for (const auto & leg : rx.legs()) EXPECT_EQ(leg.stamp.seq, 0u);
    EXPECT_FALSE(rx.complete(102, 20));
    EXPECT_FALSE(rx.ingest(frame(status(3, 30)), 103));
  }
}
}  // namespace
}  // namespace hn_device_protocol
