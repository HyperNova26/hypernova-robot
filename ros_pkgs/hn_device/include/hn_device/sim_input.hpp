// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <hn_link.h>
#include <hn_sim_interfaces/msg/frame.hpp>

namespace hn_device {
using Frame = hn_sim_interfaces::msg::Frame;

std::uint64_t now_ms();
std::uint32_t run_id(rclcpp::Node & node);
hn_frame unpack(const Frame & msg);
}  // namespace hn_device
