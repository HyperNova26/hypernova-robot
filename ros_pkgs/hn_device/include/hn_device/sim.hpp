// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "hn_device/sim_input.hpp"
#include <hn_sim_interfaces/msg/joint_sample.hpp>
#include <hn_sim_interfaces/msg/motion.hpp>
#include <hn_sim_interfaces/msg/report.hpp>
#include <hn_sim_interfaces/msg/request.hpp>

namespace hn_device {
using JointSample = hn_sim_interfaces::msg::JointSample;
using Motion = hn_sim_interfaces::msg::Motion;
using Report = hn_sim_interfaces::msg::Report;
using Request = hn_sim_interfaces::msg::Request;

hn_identity identity(std::uint32_t run, std::uint32_t generation);
Frame pack(const hn_frame & f);
bool sole_writer(rclcpp::Node & node, const std::string & topic,
                 const std::string & expected_node, const rclcpp::MessageInfo & info);
bool valid_motion(const Motion & motion, std::uint32_t run, std::uint64_t now);
bool valid_targets(const JointSample & sample);
}  // namespace hn_device
