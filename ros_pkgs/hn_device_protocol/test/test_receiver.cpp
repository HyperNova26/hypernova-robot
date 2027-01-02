// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <hn_receiver.h>

#include <algorithm>
#include <array>

namespace {
constexpr hn_identity session{HN_R7, HN_CONFIG_R7, 11, 12, 13};

hn_frame wire(const hn_message & msg) {
  hn_frame f{};
  EXPECT_TRUE(hn_encode(&msg, &f));
  return f;
}

hn_message message(uint8_t kind, uint32_t seq) {
  hn_message msg{};
  msg.identity = session;
  msg.kind = kind;
  msg.seq = seq;
  return msg;
}

using Group = std::array<hn_message, HN_LEGS>;
Group group(uint32_t seq, uint32_t until = 140) {
  hn_target axes[HN_AXES]{};
  for (int i = 0; i < HN_AXES; ++i)
    axes[i].q_mrad = static_cast<int16_t>(int(seq % 100) * 20 + i);
  Group result{};
  for (uint8_t p = 0; p < HN_LEGS; ++p) {
    auto & m = result[p];
    m = message(HN_CMD, seq);
    m.mode = HN_ACTIVE;
    m.part = p;
    m.body.cmd.deadline_ms = until;
    m.body.cmd.group_crc = hn_group_crc(axes);
    std::copy_n(axes + 3 * p, 3, m.body.cmd.axes);
  }
  return result;
}

class Receiver : public testing::Test {
protected:
  hn_receiver rx{};
  void SetUp() override { ASSERT_TRUE(hn_bind(&rx, session, 100)); }
  hn_result send(const hn_message & msg, uint32_t when = 100) {
    const auto f = wire(msg);
    return hn_receive(&rx, &f, when);
  }
  void deliver(const Group & batch, uint32_t when = 100) {
    for (const auto & m : batch) ASSERT_EQ(send(m, when), HN_OK);
  }
};

TEST_F(Receiver, SeparatesAssemblyAcceptanceAndApplication) {
  deliver(group(1));
  ASSERT_TRUE(rx.ready);
  EXPECT_EQ(rx.accepted, 1u);
  EXPECT_EQ(rx.applied, 0u);
  ASSERT_TRUE(hn_apply(&rx, 101));
  EXPECT_FALSE(hn_apply(&rx, 101));
  const auto next = group(2, 160);
  for (const auto & part : next) {
    EXPECT_EQ(send(part, 120), HN_OK);
    EXPECT_EQ(rx.applied, 1u);
    for (int i = 0; i < HN_AXES; ++i) EXPECT_EQ(rx.output[i].q_mrad, 20+i);
  }
  EXPECT_EQ(rx.accepted, 2u);
  ASSERT_TRUE(hn_apply(&rx, 121));
  EXPECT_EQ(rx.applied, 2u);
  for (int i = 0; i < HN_AXES; ++i) EXPECT_EQ(rx.output[i].q_mrad, 40+i);
}

TEST_F(Receiver, CheckedBindRequiresValidatorAndClosesExistingOutputsOnFailure) {
  deliver(group(1));
  ASSERT_TRUE(hn_apply(&rx, 100));
  deliver(group(2));
  auto next = session;
  ++next.generation;
  EXPECT_FALSE(hn_bind_checked(&rx, next, 100, nullptr));
  EXPECT_FALSE(rx.bound || rx.active || rx.ready);
  EXPECT_EQ(rx.rejection, HN_BLOCKED);
  EXPECT_FALSE(hn_apply(&rx, 100));
  EXPECT_EQ(rx.accepted, 2u);
  EXPECT_EQ(rx.applied, 1u);
}

TEST_F(Receiver, CheckedTargetsRunAfterGroupCrcAndBeforeAcceptance) {
  const auto validate = [](const hn_target *axes) { return axes[HN_AXES - 1].q_mrad <= 51; };
  rx = {};
  ASSERT_TRUE(hn_bind_checked(&rx, session, 100, validate));
  deliver(group(1));
  ASSERT_TRUE(hn_apply(&rx, 100));
  deliver(group(2));
  auto damaged = group(3);
  ++damaged.back().body.cmd.axes[2].q_mrad;  // Re-encode each frame, keep stale group CRC.
  for (const auto & part : damaged)
    ASSERT_EQ(send(part), part.part == HN_LEGS - 1 ? HN_MIXED : HN_OK);
  ASSERT_TRUE(rx.bound && rx.ready && rx.active);
  for (const auto & part : group(4))
    ASSERT_EQ(send(part), part.part == HN_LEGS - 1 ? HN_BLOCKED : HN_OK);
  EXPECT_EQ(rx.rejection, HN_BLOCKED);
  EXPECT_FALSE(rx.bound || rx.ready || rx.active);
  EXPECT_EQ(rx.accepted, 2u);
  EXPECT_EQ(rx.applied, 1u);
  EXPECT_FALSE(hn_apply(&rx, 101));
  EXPECT_EQ(send(group(5)[0], 102), HN_BLOCKED);
  EXPECT_FALSE(hn_bind_checked(&rx, session, 103, validate));
  auto next = session;
  ++next.generation;
  EXPECT_FALSE(hn_bind(&rx, next, 104));  // Cannot downgrade to a protocol-only session.
  EXPECT_FALSE(rx.bound || rx.active || rx.ready);
  ASSERT_TRUE(hn_bind_checked(&rx, next, 104, [](const hn_target *) { return false; }));
  for (auto part : group(1)) {
    part.identity = next;
    ASSERT_EQ(send(part, 105), part.part == HN_LEGS - 1 ? HN_BLOCKED : HN_OK);
  }
  EXPECT_EQ(rx.accepted, 0u);
  EXPECT_FALSE(rx.bound);
}

TEST_F(Receiver, EveryPermutationExcept0123FailsAndDoesNotRevive) {
  const auto batch = group(7, 120);
  std::array<int, 4> order{0, 1, 2, 3};
  while (std::next_permutation(order.begin(), order.end())) {
    rx = {};
    ASSERT_TRUE(hn_bind(&rx, session, 100));
    for (int index : order) send(batch[index]);
    EXPECT_EQ(rx.accepted, 0u);
    EXPECT_FALSE(hn_apply(&rx, 102));
    for (const auto & m : group(7, 190)) EXPECT_NE(send(m, 121), HN_OK);
    EXPECT_FALSE(hn_apply(&rx, 122));
  }
}

TEST_F(Receiver, MissingDuplicateAndDamagedPartsPreservePreviousOutputOnlyUntilExpiry) {
  for (unsigned bad = 0; bad < HN_LEGS; ++bad) {
    for (int fault = 0; fault < 3; ++fault) {
      rx = {};
      ASSERT_TRUE(hn_bind(&rx, session, 100));
      deliver(group(1));
      ASSERT_TRUE(hn_apply(&rx, 101));
      for (const auto & m : group(2, 180)) {
        if (m.part != bad) {
          send(m, 110);
        } else if (fault == 1) {
          auto f = wire(m);
          f.data[41] ^= 0x10;
          EXPECT_EQ(hn_receive(&rx, &f, 110), HN_BAD_FRAME);
        } else if (fault == 2) {
          ASSERT_EQ(send(m, 110), HN_OK);
          ASSERT_EQ(send(m, 110), HN_ORDER);
        }
      }
      // A duplicate final piece arrives after all four valid pieces were accepted.
      if (bad == 3 && fault == 2) {
        EXPECT_EQ(rx.accepted, 2u);
        EXPECT_TRUE(hn_apply(&rx, 111));
        EXPECT_FALSE(hn_apply(&rx, 112));
        continue;
      }
      EXPECT_EQ(rx.accepted, 1u);
      EXPECT_FALSE(hn_apply(&rx, 111));
      EXPECT_TRUE(rx.active);
      EXPECT_EQ(hn_tick(&rx, 140), HN_DEADLINE);
      EXPECT_FALSE(rx.active);
      EXPECT_FALSE(rx.bound);
    }
  }
}

TEST_F(Receiver, MixedIdentityDeadlineGroupAndRecomputedFrameChecksumsFail) {
  for (int fault = 0; fault < 5; ++fault) {
    auto g = group(fault + 1);
    switch (fault) {
      case 0: ++g[1].identity.generation; break;
      case 1: ++g[1].identity.config; break;
      case 2: ++g[1].body.cmd.deadline_ms; break;
      case 3: ++g[1].body.cmd.group_crc; break;
      case 4: ++g[1].body.cmd.axes[1].tau_mNm; break;
    }
    for (auto & m : g) send(m);
    EXPECT_EQ(rx.accepted, 0u);
    EXPECT_FALSE(hn_apply(&rx, 100));
  }
  ASSERT_EQ(send(group(6)[0]), HN_OK);
  ASSERT_EQ(send(group(7)[1]), HN_ORDER);
  EXPECT_EQ(send(group(7)[0]), HN_ORDER);
  deliver(group(8));
  EXPECT_TRUE(hn_apply(&rx, 105));
}

TEST_F(Receiver, DeadlineEnforcedBeforeEveryPartAndAgainAtApply) {
  EXPECT_EQ(send(group(1, 100)[0]), HN_DEADLINE);
  EXPECT_EQ(send(group(2, 201)[0]), HN_DEADLINE);
  EXPECT_EQ(send(group(3, 200)[0]), HN_OK);
  EXPECT_EQ(send(group(3, 200)[1], 200), HN_DEADLINE);
  EXPECT_EQ(send(group(3, 250)[0], 200), HN_ORDER);
  deliver(group(4, 230), 201);
  EXPECT_FALSE(hn_apply(&rx, 230));
  EXPECT_FALSE(rx.bound);
  EXPECT_EQ(rx.accepted, 4u);
  EXPECT_EQ(rx.applied, 0u);
}

TEST_F(Receiver, OrdinaryCommandReceiverCannotActivateHandoverOrRenewMotion) {
  deliver(group(1));
  ASSERT_TRUE(hn_apply(&rx, 100));
  EXPECT_EQ(send(message(HN_HANDOVER, 1), 110), HN_DIRECTION);
  EXPECT_EQ(rx.active_until, 140u);
  EXPECT_EQ(hn_tick(&rx, 140), HN_DEADLINE);
  EXPECT_FALSE(rx.bound);
  EXPECT_FALSE(rx.active);
}

TEST_F(Receiver, HeartbeatsCannotKeepMotionAliveAndClockRollbackBlocks) {
  deliver(group(1));
  ASSERT_TRUE(hn_apply(&rx, 100));
  EXPECT_EQ(send(message(HN_HOST_HB, 1), 110), HN_OK);
  EXPECT_EQ(send(message(HN_HOST_HB, 1), 120), HN_ORDER);
  EXPECT_EQ(send(message(HN_HOST_HB, 2), 139), HN_OK);
  EXPECT_EQ(send(message(HN_HOST_HB, 3), 140), HN_DEADLINE);
  EXPECT_FALSE(rx.active);
  EXPECT_EQ(send(group(2, 180)[0], 141), HN_BLOCKED);
  auto next = session;
  ++next.generation;
  ASSERT_TRUE(hn_bind(&rx, next, 200));
  EXPECT_EQ(hn_tick(&rx, 199), HN_CLOCK);
  EXPECT_FALSE(rx.bound);
}

TEST_F(Receiver, StopPreemptsPartialAndReadyThenRequiresFreshSession) {
  deliver(group(1));
  ASSERT_TRUE(hn_apply(&rx, 100));
  deliver(group(2));
  EXPECT_EQ(send(group(3)[0]), HN_OK);
  EXPECT_EQ(send(message(HN_STOP, 1)), HN_OK);
  EXPECT_FALSE(rx.active || rx.ready || rx.bound);
  EXPECT_FALSE(hn_apply(&rx, 101));
  EXPECT_FALSE(hn_bind(&rx, session, 102));
  auto next = session;
  ++next.generation;
  ASSERT_TRUE(hn_bind(&rx, next, 103));
  EXPECT_EQ(send(group(3)[1], 104), HN_SESSION);
  auto fresh = group(1);
  for (auto & m : fresh) m.identity = next;
  deliver(fresh, 105);
  EXPECT_TRUE(hn_apply(&rx, 106));
  hn_block(&rx);  // Local simulated fault does not wait for a STOP frame.
  EXPECT_FALSE(rx.active || rx.bound);
}

TEST_F(Receiver, RebootOnEitherSideInvalidatesPartialAndPreviouslyAppliedCommands) {
  for (bool host : {true, false}) {
    rx = {};
    ASSERT_TRUE(hn_bind(&rx, session, 100));
    deliver(group(1));
    ASSERT_TRUE(hn_apply(&rx, 100));
    EXPECT_EQ(send(group(2)[0]), HN_OK);
    auto m = group(2)[1];
    if (host) ++m.identity.host_boot;
    else ++m.identity.mcu_boot;
    EXPECT_EQ(send(m), HN_SESSION);
    EXPECT_FALSE(rx.active || rx.bound || rx.ready);
    EXPECT_EQ(send(group(2)[1]), HN_BLOCKED);
    ++m.identity.generation;
    ASSERT_TRUE(hn_bind(&rx, m.identity, 100));
    EXPECT_EQ(send(group(1)[0]), HN_SESSION);
    EXPECT_FALSE(hn_apply(&rx, 100));
  }
}

TEST_F(Receiver, BoardPairsDirectionAndSequenceRollover) {
  EXPECT_EQ(send(message(HN_IMU, 1)), HN_DIRECTION);
  deliver(group(UINT32_MAX));
  EXPECT_EQ(send(group(1)[0]), HN_ORDER);
  EXPECT_EQ(rx.accepted, UINT32_MAX);
  auto wrong = session;
  ++wrong.generation;
  wrong.config = HN_CONFIG_PCBA;
  EXPECT_FALSE(hn_bind(&rx, wrong, 100));
  EXPECT_FALSE(rx.bound);
  wrong.board = HN_PCBA;
  EXPECT_TRUE(hn_bind(&rx, wrong, 100));
}
}  // namespace
