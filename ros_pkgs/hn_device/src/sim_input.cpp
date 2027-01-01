// SPDX-License-Identifier: Apache-2.0
#include "hn_device/sim_input.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <stdexcept>

namespace hn_device {

std::uint64_t now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::uint32_t run_id(rclcpp::Node & node) {
  const auto id = node.declare_parameter<std::int64_t>("run_id", 0);
  const auto local = std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE");
  const auto peers = std::getenv("ROS_STATIC_PEERS");
  const auto domain = std::getenv("ROS_DOMAIN_ID");
  if (!local || std::string(local) != "LOCALHOST" || (peers && *peers) || !domain ||
      std::stoul(domain) == 0 || id <= 0 || id > UINT32_MAX)
    throw std::invalid_argument("M3 requires localhost-only discovery, a dedicated domain and run_id");
  return static_cast<std::uint32_t>(id);
}

hn_frame unpack(const Frame & msg) {
  hn_frame f{msg.id, msg.len, {}};
  std::copy(msg.data.begin(), msg.data.end(), f.data);
  return f;
}

}  // namespace hn_device
