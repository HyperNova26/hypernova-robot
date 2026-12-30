// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <hn_link.h>
#include <hn_sim_interfaces/msg/frame.hpp>
#include <hn_sim_interfaces/msg/joint_sample.hpp>
#include <hn_sim_interfaces/msg/motion.hpp>
#include <hn_sim_interfaces/msg/report.hpp>
#include <hn_sim_interfaces/msg/request.hpp>

namespace hn_device {
using Frame = hn_sim_interfaces::msg::Frame;
using JointSample = hn_sim_interfaces::msg::JointSample;
using Motion = hn_sim_interfaces::msg::Motion;
using Report = hn_sim_interfaces::msg::Report;
using Request = hn_sim_interfaces::msg::Request;

std::uint64_t now_ms();
std::uint32_t run_id(rclcpp::Node & node);
hn_identity identity(std::uint32_t run, std::uint32_t generation);
hn_frame unpack(const Frame & msg);
Frame pack(const hn_frame & f);
bool sole_writer(rclcpp::Node & node, const std::string & topic,
                 const std::string & expected_node, const rclcpp::MessageInfo & info);
bool valid_motion(const Motion & motion, std::uint32_t run, std::uint64_t now);
bool valid_targets(const JointSample & sample);
}  // namespace hn_device
