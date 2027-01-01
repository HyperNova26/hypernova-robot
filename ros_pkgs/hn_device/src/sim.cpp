// SPDX-License-Identifier: Apache-2.0
#include "hn_device/sim.hpp"
#include "limits.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

#include <hn_mapping.h>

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

hn_identity identity(std::uint32_t run, std::uint32_t generation) {
  // One supervisor run represents one pair of fresh simulated boots.
  constexpr auto board = HN_R7;
  return {board, hn_board_config(board), run, run, generation};
}

hn_frame unpack(const Frame & msg) {
  hn_frame f{msg.id, msg.len, {}};
  std::copy(msg.data.begin(), msg.data.end(), f.data);
  return f;
}

Frame pack(const hn_frame & f) {
  Frame msg;
  msg.id = f.id;
  msg.len = f.len;
  std::copy_n(f.data, HN_LEN, msg.data.begin());
  return msg;
}

bool sole_writer(rclcpp::Node & node, const std::string & topic,
                 const std::string & expected_node, const rclcpp::MessageInfo & info) {
  const auto endpoints = node.get_publishers_info_by_topic(topic);
  if (endpoints.size() != 1 || endpoints.front().node_name() != expected_node ||
      endpoints.front().node_namespace() != "/") return false;
  const auto & gid = endpoints.front().endpoint_gid();
  return std::equal(gid.begin(), gid.end(), info.get_rmw_message_info().publisher_gid.data);
}

bool valid_motion(const Motion & m, std::uint32_t run, std::uint64_t now) {
  const auto & v = m.twist;
  return m.run_id == run && m.generation && m.seq && m.active &&
    (m.mode == Motion::AUTO || m.mode == Motion::TELEOP) &&
    m.issued_ms <= now && now < m.expires_ms && m.expires_ms - m.issued_ms <= 80 &&
    std::hypot(v.linear.x, v.linear.y) <= 1.0 && std::abs(v.angular.z) <= 1.5 &&
    v.linear.z == 0 && v.angular.x == 0 && v.angular.y == 0;
}

bool valid_targets(const JointSample & sample) {
  const auto & cmd = sample.command;
  const auto & t = cmd.targets;
  static_assert(std::size(limits::axes) == HN_AXES);
  if (cmd.mode != cmd.MODE_ACTIVE || t.name.size() != HN_AXES ||
      t.position.size() != HN_AXES || t.velocity.size() != HN_AXES ||
      t.effort.size() != HN_AXES || t.kp.size() != HN_AXES || t.kd.size() != HN_AXES)
    return false;
  std::array<float, HN_AXES> angles{};
  std::array<bool, HN_AXES> seen{};
  for (unsigned i = 0; i < HN_AXES; ++i) {
    const auto axis = std::find_if(std::begin(limits::axes), std::end(limits::axes),
      [&](const auto & a) { return t.name[i] == a.name; });
    if (axis == std::end(limits::axes)) return false;
    const auto j = axis - limits::axes;
    if (seen[j] || !(axis->lo <= t.position[i] && t.position[i] <= axis->hi &&
        std::abs(t.velocity[i]) <= limits::velocity && std::abs(t.effort[i]) <= limits::effort &&
        t.kp[i] >= 0 && t.kp[i] <= limits::kp && t.kd[i] >= 0 && t.kd[i] <= limits::kd))
      return false;
    seen[j] = true;
    angles[j] = t.position[i];
  }
  // Check both the proposed angles and those actually representable on IF-12.
  for (const int leg : {0, 1}) {
    const auto outward = (leg == 0 ? 1 : -1) * angles[3 * leg];
    const auto hip = std::max(0.0f, outward);
    const auto thigh = angles[3 * leg + 1];
    // The wire is in integer milliradians. Use the profile's exact decimal
    // coefficients there instead of evaluating the boundary twice in float32.
    constexpr auto scale = 1000;
    constexpr auto slope = static_cast<int>(limits::slope * scale + .5);
    constexpr auto intercept = static_cast<int>(limits::intercept * scale + .5);
    static_assert(slope / 1000. == limits::slope && intercept / 1000. == limits::intercept);
    const auto h = std::lround(hip * 1000.), t = std::lround(thigh * 1000.);
    if (scale * t + slope * h > scale * intercept) return false;
    // Only an exact float32 representation of BOTH grid coordinates is
    // covered by the integer test alone. Never round an unsafe proposal in.
    const bool on_grid = hip == static_cast<float>(h / 1000.) && thigh == static_cast<float>(t / 1000.);
    if (!on_grid && thigh + limits::slope * hip > limits::intercept) return false;
  }
  return true;
}
}  // namespace hn_device
