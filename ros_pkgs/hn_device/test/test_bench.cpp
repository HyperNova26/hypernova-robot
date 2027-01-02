// SPDX-License-Identifier: Apache-2.0
#include "hn_device/bench.hpp"
#include "hn_device/bench_diagnostics.hpp"

#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

namespace hn_device {
namespace {
constexpr std::uint32_t run = 37;
constexpr std::uint64_t start = 50'000;  // Host and MCU clocks have different origins.
constexpr hn_identity session{HN_R7, HN_CONFIG_R7, run, 1, 1};

hn_message message(std::uint8_t kind, std::uint32_t seq = 1, std::uint32_t tick = 1000) {
  hn_message m{};
  m.identity = session;
  m.kind = kind;
  m.seq = seq;
  if (kind == HN_STATUS) {
    auto & s = m.body.status;
    s.mcu_ms = tick;
    s.valid = HN_ESTOP | HN_CONTACTOR | HN_VMOT | HN_BATTERY;
    s.flags = HN_CONTACTOR;
    s.bus_mv = 23250;
    s.battery_permille = 765;
  } else if (kind == HN_FB) {
    m.body.fb.mcu_ms = tick;
    m.body.fb.valid = 7;
    m.body.fb.axes[0] = {-123, -20, 1250, 315, 0};
    m.body.fb.axes[1] = {800, 20, 0, 320, 0};
    m.body.fb.axes[2] = {-1500, 0, 0, 310, 0};
  } else if (kind == HN_IMU) {
    m.body.imu.mcu_ms = tick;
    m.body.imu.valid = 1;
  } else if (kind == HN_CMD) {
    m.mode = HN_ACTIVE;
    m.body.cmd.deadline_ms = tick + 50;
  }
  return m;
}

hn_frame wire(const hn_message & m) {
  hn_frame f{};
  EXPECT_TRUE(hn_encode(&m, &f));
  return f;
}

class BenchTest : public testing::Test {
protected:
  Bench bench{run, "R7", "FL", "SIM_MCU"};
  BenchDiagnostics diagnostics;

  Bench::Fields report(std::uint64_t elapsed, const char * event = "TICK") {
    auto fields = bench.snapshot(start + elapsed);
    fields["event"] = event;
    diagnostics.append(fields);
    EXPECT_EQ(fields.at("bench_version"), "1");
    EXPECT_EQ(fields.at("motion_allowed"), "false");
    EXPECT_EQ(fields.at("restart_allowed"), "false");
    EXPECT_EQ(fields.at("body_support"), "UNKNOWN");
    return fields;
  }

  bool receive(const hn_message & m, std::uint64_t elapsed = 0) {
    return bench.ingest(wire(m), start + elapsed, start + elapsed);
  }
};

TEST(BenchConfig, RejectsUnknownConfigurationsAndPhysicalSources) {
  EXPECT_THROW(Bench(0, "R7", "FL", "SIM_MCU"), std::invalid_argument);
  EXPECT_THROW(Bench(run, "L3", "FL", "SIM_MCU"), std::invalid_argument);
  EXPECT_THROW(Bench(run, "R7", "ALL", "SIM_MCU"), std::invalid_argument);
  EXPECT_THROW(Bench(run, "PCBA", "RR", "REAL"), std::invalid_argument);
  Bench bench(run, "R7", "FL", "SIM_MCU");
  EXPECT_TRUE(bench.matches(Bench::firmware, "FL", "SIM_MCU"));
  EXPECT_FALSE(bench.matches("unknown", "FL", "SIM_MCU"));
  EXPECT_FALSE(bench.matches(Bench::firmware, "FR", "SIM_MCU"));
  EXPECT_FALSE(bench.matches(Bench::firmware, "FL", "MUJOCO"));
}

TEST(BenchConfig, SelectsOnlyTheThreeMappedAxesForEveryBoardAndLeg) {
  const std::string legs[] = {"FL", "FR", "RL", "RR"};
  const std::string joints[] = {"hip", "thigh", "calf"};
  const std::string buses[][4] = {{"USART2", "USART3", "UART4", "UART5"},
                                  {"UART4", "USART1", "USART3", "UART5"}};
  for (unsigned board : {0u, 1u}) {
    for (std::uint8_t leg = 0; leg < HN_LEGS; ++leg) {
      SCOPED_TRACE(legs[leg] + " " + buses[board][leg]);
      Bench bench(run, board ? "R7" : "PCBA", legs[leg], "MUJOCO");
      auto status = message(HN_STATUS);
      if (!board) status.identity = {HN_PCBA, HN_CONFIG_PCBA, run, 1, 1};
      auto fb = message(HN_FB);
      fb.identity = status.identity;
      fb.part = leg;
      ASSERT_TRUE(bench.ingest(wire(status), start, start));
      ASSERT_TRUE(bench.ingest(wire(fb), start, start));
      const auto s = bench.snapshot(start);
      for (unsigned j = 0; j < 3; ++j) {
        const auto key = joints[j] + ".";
        EXPECT_EQ(s.at(key + "name"), legs[leg] + "_" + joints[j] + "_joint");
        EXPECT_EQ(s.at(key + "bus"), buses[board][leg]);
        EXPECT_EQ(s.at(key + "motor_id"), std::to_string(j));
        EXPECT_EQ(s.at(key + "state"), "VALID");
      }
      EXPECT_DOUBLE_EQ(std::stod(s.at("hip.position")), -0.123);
      EXPECT_DOUBLE_EQ(std::stod(s.at("hip.velocity")), -0.020);
      EXPECT_DOUBLE_EQ(std::stod(s.at("hip.effort")), 1.25);
      EXPECT_DOUBLE_EQ(std::stod(s.at("hip.temperature")), 31.5);
    }
  }
}

TEST_F(BenchTest, RequiresStatusAndDoesNotInventMeasurementsFromLinkHealth) {
  EXPECT_FALSE(receive(message(HN_FB)));
  EXPECT_FALSE(receive(message(HN_IMU)));
  auto s = bench.snapshot(start);
  EXPECT_EQ(s.at("link"), "WAITING");
  EXPECT_EQ(s.at("status.state"), "UNAVAILABLE");
  EXPECT_EQ(s.at("hip.state"), "UNAVAILABLE");
  EXPECT_TRUE(s.at("hip.position").empty());
  EXPECT_TRUE(s.at("estop").empty());
  ASSERT_TRUE(receive(message(HN_STATUS)));
  ASSERT_TRUE(receive(message(HN_IMU)));
  s = bench.snapshot(start);
  EXPECT_EQ(s.at("link"), "CONNECTED");
  EXPECT_EQ(s.at("stop"), "UNKNOWN");
  EXPECT_EQ(s.at("estop"), "false");
  EXPECT_EQ(s.at("contactor"), "true");
  EXPECT_DOUBLE_EQ(std::stod(s.at("bus_volts")), 23.25);
  EXPECT_DOUBLE_EQ(std::stod(s.at("battery_fraction")), 0.765);
  EXPECT_EQ(s.at("imu.state"), "VALID");
  EXPECT_EQ(s.at("imu.seq"), "1");
  auto unknown = message(HN_STATUS, 2, 1010);
  unknown.body.status.valid = 0;
  ASSERT_TRUE(receive(unknown, 10));
  s = bench.snapshot(start + 10);
  for (const auto * key : {"estop", "contactor", "bus_volts", "battery_fraction"})
    EXPECT_TRUE(s.at(key).empty()) << key;
}

TEST_F(BenchTest, RejectsForeignIdentitiesWrongLegCorruptionAndControlTraffic) {
  ASSERT_TRUE(receive(message(HN_STATUS)));
  auto wrong = message(HN_FB);
  wrong.identity = {HN_PCBA, HN_CONFIG_PCBA, run, 1, 1};
  EXPECT_FALSE(receive(wrong));
  wrong.identity = session;
  ++wrong.identity.mcu_boot;
  EXPECT_FALSE(receive(wrong));
  wrong.identity = session;
  ++wrong.identity.host_boot;
  EXPECT_FALSE(receive(wrong));
  wrong.identity = session;
  wrong.part = 1;
  EXPECT_FALSE(receive(wrong));
  auto damaged = wire(message(HN_FB));
  damaged.data[32] ^= 1;
  EXPECT_FALSE(bench.ingest(damaged, start, start));
  for (auto kind : {HN_CMD, HN_HOST_HB, HN_STOP}) EXPECT_FALSE(receive(message(kind)));
  const auto s = bench.snapshot(start);
  EXPECT_EQ(s.at("rejected"), "8");
  EXPECT_FALSE(s.at("last_rejection").empty());
  EXPECT_EQ(s.at("hip.state"), "UNAVAILABLE");
  EXPECT_EQ(s.at("stop"), "UNKNOWN");
}

TEST_F(BenchTest, CaptureWindowExcludesFutureAndExactly120msOldFrames) {
  const auto status = wire(message(HN_STATUS));
  EXPECT_FALSE(bench.ingest(status, start + 1, start));
  EXPECT_FALSE(bench.ingest(status, start - 120, start));
  ASSERT_TRUE(bench.ingest(status, start - 119, start));
  EXPECT_EQ(bench.snapshot(start).at("status.seq"), "1");
}

TEST_F(BenchTest, DuplicateAndUnchangedMcuTimesCannotRenewTheLastPosition) {
  ASSERT_TRUE(receive(message(HN_STATUS)));
  ASSERT_TRUE(receive(message(HN_FB)));
  EXPECT_FALSE(receive(message(HN_FB, 1, 1090), 90));
  EXPECT_FALSE(receive(message(HN_FB, 2, 1000), 100));
  EXPECT_EQ(bench.snapshot(start + 119).at("hip.state"), "VALID");
  const auto s = bench.snapshot(start + 120);
  EXPECT_EQ(s.at("hip.state"), "STALE");
  EXPECT_EQ(s.at("stop"), "UNKNOWN");
  for (const auto * key : {"hip.position", "hip.velocity", "hip.effort", "hip.temperature"})
    EXPECT_TRUE(s.at(key).empty()) << key;
}

TEST_F(BenchTest, DelayedFirstFeedbackExpiresByMcuMeasurementTime) {
  ASSERT_TRUE(receive(message(HN_STATUS)));
  ASSERT_TRUE(receive(message(HN_FB, 1, 1005), 100));
  EXPECT_EQ(bench.snapshot(start + 124).at("hip.state"), "VALID");
  EXPECT_EQ(bench.snapshot(start + 125).at("hip.state"), "STALE");
}

TEST_F(BenchTest, FreshAxesCannotMaskStaleStatusOrAThreeHundredMsGapBetweenSnapshots) {
  ASSERT_TRUE(receive(message(HN_STATUS)));
  ASSERT_TRUE(receive(message(HN_FB, 1, 1110), 110));
  EXPECT_EQ(bench.snapshot(start + 119).at("stop"), "STOPPED");
  const auto s = bench.snapshot(start + 120);
  EXPECT_EQ(s.at("link"), "CONNECTED");
  EXPECT_EQ(s.at("status.state"), "STALE");
  EXPECT_EQ(s.at("hip.state"), "VALID");
  EXPECT_EQ(s.at("stop"), "UNKNOWN");
  EXPECT_FALSE(receive(message(HN_STATUS, 2, 1300), 300));
  EXPECT_EQ(bench.snapshot(start + 300).at("link"), "LOST");
}

TEST_F(BenchTest, NeverObservedAndExplicitlyInvalidAxesStayDistinct) {
  ASSERT_TRUE(receive(message(HN_STATUS)));
  auto fb = message(HN_FB);
  fb.body.fb.valid = 3;
  ASSERT_TRUE(receive(fb));
  EXPECT_EQ(bench.snapshot(start).at("calf.state"), "UNAVAILABLE");
  fb = message(HN_FB, 2, 1010);
  fb.body.fb.valid = 5;
  ASSERT_TRUE(receive(fb, 10));
  const auto s = bench.snapshot(start + 10);
  EXPECT_EQ(s.at("hip.state"), "VALID");
  EXPECT_EQ(s.at("thigh.state"), "INVALID");
  EXPECT_TRUE(s.at("thigh.velocity").empty());
  EXPECT_EQ(s.at("calf.state"), "VALID");
  EXPECT_EQ(s.at("stop"), "UNKNOWN");
  EXPECT_EQ(bench.snapshot(start + 130).at("thigh.state"), "STALE");
}

TEST_F(BenchTest, StationaryNeedsThreeGoodAxesAndFreshStatus) {
  ASSERT_TRUE(receive(message(HN_STATUS)));
  ASSERT_TRUE(receive(message(HN_FB)));
  EXPECT_EQ(bench.snapshot(start).at("stop"), "STOPPED");  // Both signs at 0.020 rad/s.
  auto fb = message(HN_FB, 2, 1010);
  fb.body.fb.axes[2].dq_mrad_s = -21;
  ASSERT_TRUE(receive(fb, 10));
  EXPECT_EQ(bench.snapshot(start + 10).at("stop"), "MOVING");
  fb = message(HN_FB, 3, 1020);
  fb.body.fb.axes[1].fault = 4;
  ASSERT_TRUE(receive(fb, 20));
  const auto s = bench.snapshot(start + 20);
  EXPECT_EQ(s.at("stop"), "UNKNOWN");
  EXPECT_EQ(s.at("thigh.state"), "INVALID");
  EXPECT_TRUE(s.at("thigh.position").empty());
  EXPECT_EQ(s.at("thigh.fault"), "4");
}

TEST_F(BenchTest, LossRequiresANewerStatusAndPreservesTheEstopLatch) {
  auto status = message(HN_STATUS);
  status.body.status.flags = HN_ESTOP;
  ASSERT_TRUE(receive(status));
  ASSERT_TRUE(receive(message(HN_FB, 1, 1299), 299));
  EXPECT_EQ(bench.snapshot(start + 299).at("link"), "CONNECTED");
  const auto lost = bench.snapshot(start + 300);
  EXPECT_EQ(lost.at("link"), "LOST");
  EXPECT_EQ(lost.at("stop"), "UNKNOWN");
  EXPECT_EQ(lost.at("status.state"), "STALE");
  EXPECT_TRUE(lost.at("bus_volts").empty());
  EXPECT_FALSE(receive(message(HN_STATUS, 2, 1301), 301));
  auto fb = message(HN_FB, 2, 1302);
  ++fb.identity.generation;
  EXPECT_FALSE(receive(fb, 302));
  status = message(HN_STATUS, 1, 1303);
  ++status.identity.generation;
  ASSERT_TRUE(receive(status, 303));
  EXPECT_FALSE(receive(message(HN_STATUS, 3, 1304), 304));
  EXPECT_FALSE(receive(message(HN_FB, 3, 1305), 305));
  const auto s = bench.snapshot(start + 305);
  EXPECT_EQ(s.at("link"), "CONNECTED");
  EXPECT_EQ(s.at("hip.state"), "UNAVAILABLE");
  EXPECT_EQ(s.at("estop"), "false");
  EXPECT_EQ(s.at("estop_latched"), "true");
  EXPECT_EQ(s.at("stop"), "UNKNOWN");
}

TEST_F(BenchTest, RebootBetweenTwoHeartbeatsRetiresPreviousMeasurementsImmediately) {
  ASSERT_TRUE(receive(message(HN_STATUS)));
  ASSERT_TRUE(receive(message(HN_FB)));
  ASSERT_EQ(bench.snapshot(start).at("stop"), "STOPPED");
  auto early = message(HN_FB);
  early.identity.generation = 3;
  early.identity.mcu_boot = 2;
  EXPECT_FALSE(receive(early, 10));
  EXPECT_EQ(bench.snapshot(start + 10).at("stop"), "UNKNOWN");
  auto delayed = message(HN_STATUS, 2, 1010);
  delayed.identity.generation = 2;
  EXPECT_FALSE(receive(delayed, 11));
  auto next = message(HN_STATUS);
  next.identity = early.identity;
  ASSERT_TRUE(receive(next, 12));
  EXPECT_EQ(bench.snapshot(start + 12).at("hip.state"), "UNAVAILABLE");
}

TEST_F(BenchTest, RegressingHostClockDoesNotRevalidateCachedMeasurements) {
  ASSERT_TRUE(receive(message(HN_STATUS)));
  ASSERT_TRUE(receive(message(HN_FB)));
  EXPECT_EQ(bench.snapshot(start - 1).at("link"), "LOST");
  EXPECT_FALSE(receive(message(HN_STATUS, 2, 1001), 1));
  EXPECT_EQ(bench.snapshot(start + 1).at("stop"), "UNKNOWN");
}

TEST_F(BenchTest, SensorAgeIncludesTimeSpentInTheRosQueue) {
  ASSERT_TRUE(bench.ingest(wire(message(HN_STATUS)), start, start + 100));
  ASSERT_TRUE(bench.ingest(wire(message(HN_FB, 1, 910)), start, start + 100));
  auto s = bench.snapshot(start + 100);
  EXPECT_EQ(s.at("status.state"), "VALID");
  EXPECT_EQ(s.at("hip.state"), "STALE");  // 90 ms behind MCU status + 100 ms in DDS.
  EXPECT_EQ(s.at("hip.captured_ms"), std::to_string(start));
  EXPECT_EQ(s.at("hip.rx_ms"), std::to_string(start + 100));
  EXPECT_EQ(s.at("stop"), "UNKNOWN");
  EXPECT_FALSE(bench.ingest(wire(message(HN_FB, 2, 1010)), start - 1, start + 101));
}

TEST_F(BenchTest, ContradictoryFirstStatusStillRecordsEstopAndUnexpectedCommands) {
  auto status = message(HN_STATUS);
  status.body.status.flags = HN_ESTOP;
  status.body.status.fault_bits = 4;
  status.body.status.applied = 1;
  EXPECT_FALSE(receive(status));
  EXPECT_EQ(bench.snapshot(start).at("link"), "WAITING");
  ASSERT_TRUE(receive(message(HN_STATUS, 2, 1010), 10));
  const auto s = bench.snapshot(start + 10);
  EXPECT_EQ(s.at("estop"), "false");
  EXPECT_EQ(s.at("estop_latched"), "true");
  EXPECT_EQ(s.at("faults_latched"), "4");
  EXPECT_EQ(s.at("unexpected_activity"), "true");
}

TEST_F(BenchTest, RetainsFaultEvidenceWithoutReplacingCurrentValuesOnReplay) {
  ASSERT_TRUE(receive(message(HN_STATUS, 2, 1010)));
  ASSERT_TRUE(receive(message(HN_FB, 2, 1010)));
  auto replay = message(HN_STATUS);
  replay.body.status.flags = HN_ESTOP;
  replay.body.status.fault_bits = 8;
  EXPECT_FALSE(receive(replay, 5));
  auto older = message(HN_FB);
  older.body.fb.axes[1].fault = 16;
  EXPECT_FALSE(receive(older, 6));
  auto s = bench.snapshot(start + 6);
  EXPECT_EQ(s.at("estop"), "false");
  EXPECT_EQ(s.at("estop_latched"), "true");
  EXPECT_EQ(s.at("faults_latched"), "8");
  EXPECT_EQ(s.at("thigh.fault_latched"), "16");
  EXPECT_EQ(s.at("thigh.seq"), "2");
  auto activity = message(HN_STATUS, 3, 1020);
  activity.body.status.accepted = activity.body.status.applied = 1;
  ASSERT_TRUE(receive(activity, 10));
  EXPECT_EQ(bench.snapshot(start + 10).at("unexpected_activity"), "true");
}

TEST_F(BenchTest, PassiveObservationDistinguishesMissingInvalidStaleAndLost) {
  EXPECT_EQ(report(0, "START").at("observation"), "STARTING");
  EXPECT_EQ(report(0).at("observation"), "WAITING");
  ASSERT_TRUE(receive(message(HN_STATUS)));
  EXPECT_EQ(report(0).at("observation"), "UNMEASURED");
  ASSERT_TRUE(receive(message(HN_FB)));
  const auto good = report(0);
  EXPECT_EQ(good.at("observation"), "OBSERVED");
  EXPECT_EQ(good.at("stop"), "STOPPED");
  EXPECT_EQ(good.at("imu.state"), "UNAVAILABLE");
  auto fb = message(HN_FB, 2, 1010);
  fb.body.fb.valid = 5;
  ASSERT_TRUE(receive(fb, 10));
  EXPECT_EQ(report(10).at("observation"), "INVALID");
  ASSERT_TRUE(receive(message(HN_STATUS, 2, 1110), 110));
  EXPECT_EQ(report(120).at("observation"), "STALE");
  const auto lost = report(410);
  EXPECT_EQ(lost.at("observation"), "NEED_GENERATION");
  EXPECT_TRUE(lost.at("first_hazard").empty());
  EXPECT_TRUE(lost.at("first_hazard_ms").empty());
  EXPECT_TRUE(lost.at("hazards").empty());
}

TEST_F(BenchTest, MissingPowerObservationIsNotAClaimOfPowerLoss) {
  auto status = message(HN_STATUS);
  status.body.status.valid = HN_ESTOP | HN_CONTACTOR;
  ASSERT_TRUE(receive(status));
  ASSERT_TRUE(receive(message(HN_FB)));
  const auto s = report(0);
  EXPECT_EQ(s.at("observation"), "UNMEASURED");
  EXPECT_TRUE(s.at("bus_volts").empty());
  EXPECT_TRUE(s.at("hazards").empty());
  EXPECT_EQ(s.at("stop"), "STOPPED");
  status = message(HN_STATUS, 2, 1010);
  status.body.status.valid &= ~HN_BATTERY;
  status.body.status.bus_mv = 0;
  ASSERT_TRUE(receive(status, 10));
  const auto observed = report(10);
  EXPECT_EQ(observed.at("observation"), "OBSERVED");
  EXPECT_DOUBLE_EQ(std::stod(observed.at("bus_volts")), 0.);
  EXPECT_TRUE(observed.at("battery_fraction").empty());
  EXPECT_TRUE(observed.at("hazards").empty());
}

TEST_F(BenchTest, DiagnosticsRetainFirstHazardThroughFurtherFaultsAndNewGeneration) {
  ASSERT_TRUE(receive(message(HN_STATUS)));
  auto fb = message(HN_FB, 1, 1011);
  fb.body.fb.axes[2].fault = 16;
  ASSERT_TRUE(receive(fb, 11));
  auto s = report(11, "FB");
  EXPECT_EQ(s.at("observation"), "INVALID");
  EXPECT_EQ(s.at("first_hazard"), "CALF_FAULT");
  EXPECT_EQ(s.at("first_hazard_ms"), std::to_string(start + 11));
  auto status = message(HN_STATUS, 2, 1020);
  status.body.status.flags = HN_ESTOP;
  status.body.status.fault_bits = 4;
  ASSERT_TRUE(receive(status, 20));
  s = report(20, "STATUS");
  EXPECT_EQ(s.at("hazards"), "ESTOP|BOARD_FAULT|CALF_FAULT");
  EXPECT_EQ(s.at("first_hazard"), "CALF_FAULT");
  bench.disconnect();
  EXPECT_EQ(report(25).at("observation"), "NEED_GENERATION");
  status = message(HN_STATUS);
  ++status.identity.generation;
  ASSERT_TRUE(receive(status, 30));
  EXPECT_EQ(report(30).at("observation"), "UNMEASURED");
  fb = message(HN_FB);
  fb.identity = status.identity;
  ASSERT_TRUE(receive(fb, 30));
  s = report(30, "FB");
  EXPECT_EQ(s.at("observation"), "OBSERVED");
  EXPECT_EQ(s.at("stop"), "STOPPED");
  EXPECT_EQ(s.at("first_hazard"), "CALF_FAULT");
  EXPECT_EQ(s.at("first_hazard_ms"), std::to_string(start + 11));
  EXPECT_EQ(s.at("hazards"), "ESTOP|BOARD_FAULT|CALF_FAULT");
}

TEST_F(BenchTest, RejectedHazardsUseDetectionTimeAndDeterministicTieOrder) {
  auto status = message(HN_STATUS);
  status.body.status.flags = HN_ESTOP;
  status.body.status.applied = 1;
  status.body.status.fault_bits = 8;
  ASSERT_FALSE(bench.ingest(wire(status), start, start + 15));
  auto s = report(15, "REJECT");
  EXPECT_EQ(s.at("observation"), "WAITING");
  EXPECT_EQ(s.at("first_hazard"), "ESTOP");
  EXPECT_EQ(s.at("first_hazard_ms"), std::to_string(start + 15));
  EXPECT_EQ(s.at("hazards"), "ESTOP|UNEXPECTED_ACTIVITY|BOARD_FAULT");
  ASSERT_TRUE(receive(message(HN_STATUS), 16));
  auto fb = message(HN_FB);
  fb.body.fb.axes[0].fault = 4;
  fb.body.fb.axes[1].fault = 16;
  ASSERT_TRUE(receive(fb, 16));
  s = report(16, "FB");
  EXPECT_EQ(s.at("hazards"), "ESTOP|UNEXPECTED_ACTIVITY|BOARD_FAULT|HIP_FAULT|THIGH_FAULT");
  EXPECT_EQ(s.at("first_hazard_ms"), std::to_string(start + 15));
}
}  // namespace
}  // namespace hn_device
