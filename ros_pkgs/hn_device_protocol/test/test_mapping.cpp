// SPDX-License-Identifier: Apache-2.0
#include "hn_device_protocol/host.hpp"
#include "hn_mapping.h"

#include <gtest/gtest.h>

#include <limits>

namespace hn_device_protocol {
namespace {

TEST(Mapping, EveryHostSlotResolvesToItsPinnedLegPort) {
  const std::array<hn_uart_id, HN_LEGS> pcba{HN_USART2, HN_USART3, HN_UART4, HN_UART5};
  const std::array<hn_uart_id, HN_LEGS> r7{HN_UART4, HN_USART1, HN_USART3, HN_UART5};
  for (auto board : {HN_PCBA, HN_R7}) {
    const auto p = profile(board);
    ASSERT_TRUE(valid_profile(p));
    const hn_identity id{p.board, p.config, 1, 2, 3};
    const auto & ports = board == HN_PCBA ? pcba : r7;
    for (std::size_t i = 0; i < p.axes.size(); ++i) {
      const auto & host = p.axes[i];
      SCOPED_TRACE(testing::Message() << "board " << board << ", " << host.name);
      EXPECT_EQ(hn_uart_route(id, i / 3), ports[i / 3]);
      EXPECT_EQ(hn_uart_leg(id, ports[i / 3]), i / 3);
      const auto * mcu = hn_lookup_axis(p.board, p.config, i);
      ASSERT_NE(mcu, nullptr);
      EXPECT_EQ(host.bus, mcu->bus);
      EXPECT_EQ(host.motor_id, mcu->motor_id);
      EXPECT_EQ(host.direction, mcu->direction);
      EXPECT_EQ(host.zero_mrad, mcu->zero_mrad);
      EXPECT_EQ(host.gear_centi, mcu->gear_centi);
    }
  }
}

TEST(Mapping, RejectsUnknownMismatchedAndOutOfRangeKeys) {
  EXPECT_EQ(hn_board_config(0), 0u);
  EXPECT_EQ(hn_board_config(0xff), 0u);
  const hn_identity wrong{HN_PCBA, HN_CONFIG_R7, 1, 2, 3};
  EXPECT_EQ(hn_uart_route(wrong, 0), HN_UART_NONE);
  EXPECT_EQ(hn_uart_leg(wrong, HN_UART4), HN_LEGS);
  const hn_identity id{HN_R7, HN_CONFIG_R7, 1, 2, 3};
  EXPECT_EQ(hn_uart_route(id, std::numeric_limits<unsigned>::max()), HN_UART_NONE);
  EXPECT_EQ(hn_uart_leg(id, HN_UART_NONE), HN_LEGS);
  EXPECT_EQ(hn_uart_leg(id, HN_USART2), HN_LEGS);
  EXPECT_EQ(hn_lookup_axis(0, HN_CONFIG_PCBA, 0), nullptr);
  EXPECT_EQ(hn_lookup_axis(HN_PCBA, HN_CONFIG_R7, 0), nullptr);
  EXPECT_EQ(hn_lookup_axis(HN_R7, HN_CONFIG_PCBA, 0), nullptr);
  EXPECT_EQ(hn_lookup_axis(HN_R7, 0, 0), nullptr);
  EXPECT_EQ(hn_lookup_axis(HN_PCBA, HN_CONFIG_PCBA, HN_AXES), nullptr);
  EXPECT_EQ(hn_lookup_axis(HN_R7, HN_CONFIG_R7, std::numeric_limits<std::size_t>::max()), nullptr);
}

TEST(Mapping, SyntheticRotorValuesAndInversePreserveJointUnits) {
  // Test-only ideal gearbox. Zero is the rotor angle at joint zero, in mrad.
  // IF-12 always carries joint quantities. No conversion runs in the codec.
  const hn_target joint{200, -500, 3165, 0, 0};
  for (const auto slot : {1u, 4u}) {  // FL and FR thighs, opposite signs
    const auto * a = hn_lookup_axis(HN_R7, HN_CONFIG_R7, slot);
    ASSERT_NE(a, nullptr);
    const double zero = a->zero_mrad / 1000.0;
    const double ratio = a->direction * a->gear_centi / 100.0;
    ASSERT_NE(ratio, 0.0);
    const double angle = zero + ratio * (joint.q_mrad / 1000.0);
    const double speed = ratio * (joint.dq_mrad_s / 1000.0);
    const double torque = (joint.tau_mNm / 1000.0) / ratio;
    const double sign = slot == 1 ? 1.0 : -1.0;
    EXPECT_NEAR(angle, sign * 1.268, 1e-12);    // rad
    EXPECT_NEAR(speed, -sign * 3.165, 1e-12);   // rad/s
    EXPECT_NEAR(torque, sign * 0.5, 1e-12);     // N m
    EXPECT_NEAR((angle - zero) / ratio * 1000.0, joint.q_mrad, 1e-9);
    EXPECT_NEAR(speed / ratio * 1000.0, joint.dq_mrad_s, 1e-9);
    EXPECT_NEAR(torque * ratio * 1000.0, joint.tau_mNm, 1e-9);
  }
}

}  // namespace
}  // namespace hn_device_protocol
