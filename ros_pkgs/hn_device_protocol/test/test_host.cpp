// SPDX-License-Identifier: Apache-2.0
#include "hn_device_protocol/host.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace hn_device_protocol {
namespace {
using Targets = hn_interfaces::msg::JointTargets;
constexpr auto max_tick = std::numeric_limits<std::uint32_t>::max();
constexpr auto max_host = std::numeric_limits<std::uint64_t>::max();
constexpr auto infinity = std::numeric_limits<float>::infinity();

struct Host : testing::Test {
  Profile p = profile(HN_R7);
  hn_identity id{HN_R7, HN_CONFIG_R7, 11, 22, 33};
  Timing t{10000, 40, 10005, {id, 700, 9990}};
  Command cmd;
  Batch out;

  Host() {
    cmd.mode = Command::MODE_ACTIVE;
    auto & targets = cmd.targets;
    // Policy order groups joint types. Distinct values expose any wrong slot.
    for (int joint = 0; joint < 3; ++joint) {
      for (int leg = 0; leg < HN_LEGS; ++leg) {
        const auto slot = 3 * leg + joint;
        targets.name.push_back(p.axes[slot].name);
        targets.position.push_back((slot - 6) * 0.1f);
        targets.velocity.push_back((5 - slot) * 0.25f);
        targets.effort.push_back((slot - 7) * 0.5f);
        targets.kp.push_back(25.0f + slot * 0.1f);
        targets.kd.push_back(0.5f + slot * 0.01f);
      }
    }
  }

  Error encode() { return encode_command(p, id, 42, cmd, t, out); }

  void rejected(Error reason) {
    EXPECT_EQ(encode(), reason);
    EXPECT_EQ(out.count, 0u);
    EXPECT_EQ(out.deadline_ms, 0u);
    for (const auto & frame : out.frames) EXPECT_EQ(frame.len, 0u);
  }
};

TEST_F(Host, HandoverIsNeitherCutNorAnActiveCommand) {
  hn_frame frame{};
  ASSERT_EQ(encode_handover(p, id, 42, frame), Error::Ok);
  EXPECT_EQ(frame.id, 0x081);
  hn_message m{};
  ASSERT_TRUE(hn_decode(&frame, &m));
  EXPECT_EQ(m.kind, HN_HANDOVER);
  EXPECT_EQ(m.seq, 42u);
  EXPECT_EQ(encode_handover(p, id, 0, frame), Error::Identity);
  EXPECT_EQ(frame.len, 0u);
  ++id.config;
  EXPECT_EQ(encode_handover(p, id, 42, frame), Error::Identity);
  EXPECT_EQ(frame.len, 0u);
}

TEST(Manifest, BothBoardsHaveCanonicalLegsBusesAndMotorIds) {
  const std::array<std::string, 4> leg_names{"FL", "FR", "RL", "RR"};
  const std::array<std::string, 3> joint_names{"hip", "thigh", "calf"};
  const std::array<std::string, 4> old_buses{"USART2", "USART3", "UART4", "UART5"};
  const std::array<std::string, 4> new_buses{"UART4", "USART1", "USART3", "UART5"};
  for (auto board : {HN_PCBA, HN_R7}) {
    auto p = profile(board);
    ASSERT_TRUE(valid_profile(p));
    EXPECT_EQ(p.board, board);
    EXPECT_EQ(p.config, board == HN_PCBA ? 0x50434201u : 0x52370001u);
    EXPECT_EQ(p.units, 1);
    for (std::size_t i = 0; i < p.axes.size(); ++i) {
      const auto & a = p.axes[i];
      EXPECT_EQ(a.name, leg_names[i / 3] + "_" + joint_names[i % 3] + "_joint");
      EXPECT_EQ(a.bus, (board == HN_PCBA ? old_buses : new_buses)[i / 3]);
      EXPECT_EQ(a.motor_id, i % 3);
      EXPECT_EQ(a.direction, i / 3 % 2 ? -1 : 1);
      EXPECT_EQ(a.zero_mrad, a.direction * (a.motor_id + 1));
      EXPECT_EQ(a.gear_centi, 633);
    }
  }
  EXPECT_FALSE(valid_profile(profile(0)));
  EXPECT_FALSE(valid_profile(profile(0xff)));
}

TEST_F(Host, AnyChangeToTheNamedMappingOrItsScalesInvalidatesTheConfiguration) {
  for (auto field : {&Scale::position, &Scale::velocity, &Scale::effort, &Scale::kp, &Scale::kd}) {
    p = profile(HN_R7);
    ++(p.scale.*field);
    rejected(Error::Profile);
  }
  const auto bad = [this](auto change) {
    p = profile(HN_R7);
    change(p);
    rejected(Error::Profile);
  };
  bad([](Profile & m) { m.units = 0; });
  bad([](Profile & m) { m.board = HN_PCBA; });
  bad([](Profile & m) { m.config = HN_CONFIG_PCBA; });
  bad([](Profile & m) { m.axes[1].name = m.axes[0].name; });
  bad([](Profile & m) { m.axes[1].motor_id = m.axes[0].motor_id; });
  bad([](Profile & m) { m.axes[3].bus = m.axes[0].bus; });
  bad([](Profile & m) { m.axes[4].direction *= -1; });
  bad([](Profile & m) { ++m.axes[5].zero_mrad; });
  bad([](Profile & m) { --m.axes[11].gear_centi; });
  bad([](Profile & m) { std::swap(m.axes[1], m.axes[6]); });
}

TEST_F(Host, BothBoardsDecodeFourJointSideFramesInWireOrderWithOneChecksum) {
  std::array<hn_target, HN_AXES> expected{};
  for (int i = 0; i < HN_AXES; ++i) {
    expected[i].q_mrad = (i - 6) * 100;
    expected[i].dq_mrad_s = (5 - i) * 250;
    expected[i].tau_mNm = (i - 7) * 500;
    expected[i].kp_centi = 2500 + i * 10;
    expected[i].kd_milli = 500 + i * 10;
  }
  for (auto board : {HN_R7, HN_PCBA}) {
    p = profile(board);
    id.board = p.board;
    id.config = p.config;
    t.beacon.identity = id;
    ASSERT_EQ(encode(), Error::Ok);
    ASSERT_EQ(out.count, 4u);
    EXPECT_EQ(out.host_expiry_ms, 10040u);
    EXPECT_EQ(out.deadline_ms, 748u);
    for (std::size_t leg = 0; leg < out.count; ++leg) {
      const auto & frame = out.frames[leg];
      EXPECT_EQ(frame.id, 0x120u + leg);
      hn_message m{};
      ASSERT_TRUE(hn_decode(&frame, &m));
      EXPECT_EQ(m.kind, HN_CMD);
      EXPECT_EQ(m.mode, 0xa5);
      EXPECT_NE(m.mode, cmd.mode);
      EXPECT_EQ(m.identity.board, board);
      EXPECT_EQ(m.identity.config, id.config);
      EXPECT_EQ(m.identity.host_boot, id.host_boot);
      EXPECT_EQ(m.identity.mcu_boot, id.mcu_boot);
      EXPECT_EQ(m.identity.generation, id.generation);
      EXPECT_EQ(m.part, leg);
      EXPECT_EQ(m.seq, 42u);
      EXPECT_EQ(m.body.cmd.deadline_ms, 748u);
      EXPECT_EQ(m.body.cmd.group_crc, hn_group_crc(expected.data()));
      for (int j = 0; j < 3; ++j) {
        const auto & actual = m.body.cmd.axes[j];
        const auto & want = expected[leg * 3 + j];
        EXPECT_EQ(actual.q_mrad, want.q_mrad);
        EXPECT_EQ(actual.dq_mrad_s, want.dq_mrad_s);
        EXPECT_EQ(actual.tau_mNm, want.tau_mNm);
        EXPECT_EQ(actual.kp_centi, want.kp_centi);
        EXPECT_EQ(actual.kd_milli, want.kd_milli);
      }
    }
  }
}

TEST_F(Host, RejectsMissingExtraDuplicateOrUnknownJointAndClearsPreviousFrames) {
  ASSERT_EQ(encode(), Error::Ok);
  auto & target = cmd.targets;
  const auto original = target;
  for (auto field : {&Targets::position, &Targets::velocity, &Targets::kp, &Targets::kd,
                     &Targets::effort}) {
    (target.*field).pop_back();
    rejected(Error::Shape);
    target = original;
    (target.*field).push_back(0);
    rejected(Error::Shape);
    target = original;
  }
  target.name.pop_back();
  rejected(Error::Shape);
  target = original;
  target.name.back() = target.name.front();
  rejected(Error::Name);
  target.name.back() = "FR_hip";
  rejected(Error::Name);
  target.name.back().clear();
  rejected(Error::Name);
  target = Targets{};
  rejected(Error::Shape);
}

TEST_F(Host, AllFiveQuantitiesRejectNonFiniteAndOutOfRangeBeforeRounding) {
  for (auto field : {&Targets::position, &Targets::velocity, &Targets::effort,
                     &Targets::kp, &Targets::kd}) {
    auto & value = (cmd.targets.*field).back();
    const auto original = value;
    for (auto invalid : {std::numeric_limits<float>::quiet_NaN(), infinity, -infinity}) {
      value = invalid;
      rejected(Error::Value);
    }
    const bool gain = field == &Targets::kp || field == &Targets::kd;
    value = std::nextafter(gain ? 0.0f : -32.768f, -infinity);
    rejected(Error::Value);
    value = std::nextafter(!gain ? 32.767f : (field == &Targets::kp ? 655.35f : 65.535f),
                           infinity);
    rejected(Error::Value);
    value = original;
  }
}

TEST_F(Host, AcceptsEndpointsAndRoundsHalfAwayFromZero) {
  auto & t0 = cmd.targets;
  t0.position[0] = -32.768f;
  t0.velocity[0] = 32.767f;
  t0.effort[0] = -0.0625f;
  t0.kp[0] = 655.35f;
  t0.kd[0] = 65.535f;
  t0.position[4] = 0.0625f;
  t0.kp[4] = t0.kd[4] = 0;
  ASSERT_EQ(encode(), Error::Ok);
  hn_message m{};
  ASSERT_TRUE(hn_decode(&out.frames[0], &m));
  const auto & v = m.body.cmd.axes[0];
  EXPECT_EQ(v.q_mrad, -32768);
  EXPECT_EQ(v.dq_mrad_s, 32767);
  EXPECT_EQ(v.tau_mNm, -63);
  EXPECT_EQ(v.kp_centi, 65535);
  EXPECT_EQ(v.kd_milli, 65535);
  EXPECT_EQ(m.body.cmd.axes[1].q_mrad, 63);
  EXPECT_EQ(m.body.cmd.axes[1].kp_centi, 0);
  EXPECT_EQ(m.body.cmd.axes[1].kd_milli, 0);
}

TEST_F(Host, OnlyCutBecomesPayloadFreeStopEvenWithoutAClock) {
  for (int mode = 0; mode <= 255; ++mode) {
    cmd.mode = static_cast<std::uint8_t>(mode);
    if (mode != Command::MODE_ACTIVE && mode != Command::MODE_CUT) rejected(Error::Mode);
  }
  cmd.mode = Command::MODE_CUT;
  rejected(Error::Shape);
  cmd.targets = Targets{};
  t = {};
  ASSERT_EQ(encode(), Error::Ok);
  ASSERT_EQ(out.count, 1u);
  EXPECT_EQ(out.frames[0].id, 0x080);
  hn_message m{};
  ASSERT_TRUE(hn_decode(&out.frames[0], &m));
  EXPECT_EQ(m.kind, HN_STOP);
  EXPECT_EQ(m.mode, 0);
  for (int i = 26; i < HN_LEN - 2; ++i) EXPECT_EQ(out.frames[0].data[i], 0);
  EXPECT_FALSE(can_retry(out, t));
  cmd.targets.velocity.push_back(0);
  rejected(Error::Shape);
}

TEST_F(Host, RejectsEmptyOrMismatchedSessionAndOldBeaconIdentity) {
  const auto valid = id;
  EXPECT_EQ(encode_command(p, id, 0, cmd, t, out), Error::Identity);
  id.board = HN_PCBA;
  rejected(Error::Identity);
  id = valid;
  for (auto field : {&hn_identity::config, &hn_identity::host_boot, &hn_identity::mcu_boot,
                     &hn_identity::generation}) {
    id.*field = 0;
    rejected(Error::Identity);
    id = valid;
    ++(t.beacon.identity.*field);
    rejected(Error::Beacon);
    t.beacon.identity = valid;
  }
  t.beacon.identity.board = HN_PCBA;
  rejected(Error::Beacon);
}

TEST_F(Host, UsesSourceAgeAndRejectsFutureStaleAndOverflowingClocks) {
  t.ttl_ms = HN_MAX_TTL_MS;
  t.beacon.received_ms = t.now_ms - 50;
  ASSERT_EQ(encode(), Error::Ok);
  EXPECT_EQ(out.deadline_ms, 843u);
  --t.beacon.received_ms;
  rejected(Error::Beacon);
  t.beacon.received_ms = t.now_ms + 1;
  rejected(Error::Beacon);
  t.beacon.received_ms = t.now_ms;
  for (auto ttl : {0u, 5u, 7u, 101u, max_tick}) {
    t.ttl_ms = ttl;
    rejected(Error::Time);
  }
  t.ttl_ms = 8;
  t.source_ms = t.now_ms + 1;
  rejected(Error::Time);
  t.source_ms = t.now_ms - 5;
  t.beacon.mcu_ms = max_tick - 1;
  ASSERT_EQ(encode(), Error::Ok);
  EXPECT_EQ(out.deadline_ms, max_tick);
  ++t.beacon.mcu_ms;
  rejected(Error::Time);
  t = {max_host - 2, 10, max_host - 1, {id, 700, max_host - 1}};
  rejected(Error::Time);
}

TEST_F(Host, RetryRequiresTheWholeOriginalGroup) {
  ASSERT_EQ(encode(), Error::Ok);
  ASSERT_TRUE(can_retry(out, t));
  for (auto & f : out.frames) {
    f.data[30] ^= 1;
    EXPECT_FALSE(can_retry(out, t));
    f.data[30] ^= 1;
  }
  std::swap(out.frames[2], out.frames[3]);
  EXPECT_FALSE(can_retry(out, t));
  std::swap(out.frames[2], out.frames[3]);
  hn_message modified{};
  ASSERT_TRUE(hn_decode(&out.frames[2], &modified));
  ++modified.body.cmd.axes[0].q_mrad;
  ASSERT_TRUE(hn_encode(&modified, &out.frames[2]));
  EXPECT_FALSE(can_retry(out, t));
}

TEST_F(Host, RetriesNeverRenewTheSourceLifetimeOrChangeTheWireDeadline) {
  ASSERT_EQ(encode(), Error::Ok);
  t.now_ms = 10020;
  t.beacon = {id, 730, t.now_ms};
  EXPECT_TRUE(can_retry(out, t));
  ++t.beacon.mcu_ms;
  EXPECT_TRUE(can_retry(out, t));
  EXPECT_EQ(out.deadline_ms, 748u);
  ++t.ttl_ms;
  EXPECT_FALSE(can_retry(out, t));
  --t.ttl_ms;
  ++t.source_ms;
  EXPECT_FALSE(can_retry(out, t));
  --t.source_ms;
  ++t.beacon.identity.generation;
  EXPECT_FALSE(can_retry(out, t));
  t.beacon.identity = id;
  t.now_ms = 10037;
  EXPECT_FALSE(can_retry(out, t));  // New beacon puts the MCU at the original deadline.
  t.beacon.mcu_ms = 730;
  EXPECT_TRUE(can_retry(out, t));
  ++t.now_ms;
  EXPECT_FALSE(can_retry(out, t));  // Exactly 2 ms of host lifetime remains.
  t.now_ms = 10004;
  t.beacon = {id, 700, 9990};
  EXPECT_FALSE(can_retry(out, t));
}
}  // namespace
}  // namespace hn_device_protocol
