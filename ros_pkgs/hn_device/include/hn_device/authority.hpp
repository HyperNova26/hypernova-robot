// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <hn_sim_interfaces/msg/motion.hpp>
#include <hn_sim_interfaces/msg/request.hpp>

namespace hn_device {

using Request = hn_sim_interfaces::msg::Request;
using Motion = hn_sim_interfaces::msg::Motion;

// Single-threaded SIM state machine. All callers share one monotonic clock.
class Authority {
public:
  explicit Authority(std::uint32_t run_id);
  void health(bool ready, bool stopped, std::uint64_t now_ms);
  void health(bool ready, bool stopped, std::uint64_t assessed_ms, std::uint64_t now_ms);
  void request(const Request & input, std::uint64_t now_ms);
  void block(const std::string & reason);
  void block(const std::string & reason, std::uint64_t now_ms);
  // Polling deadlines never issues a grant or consumes a sequence number.
  bool active_at(std::uint64_t now_ms);
  bool owned() const { return mode_ != Motion::NONE; }
  std::uint32_t generation() const { return generation_; }
  const geometry_msgs::msg::Twist & velocity() const { return twist_; }
  Motion tick(std::uint64_t now_ms);

private:
  struct Lease {
    std::uint32_t seq{};
    std::uint64_t issued_ms{}, expires_ms{};
  };

  bool advance(std::uint64_t now_ms);
  const char * missing(std::uint64_t now_ms) const;

  const std::uint32_t run_id_;
  std::uint32_t generation_{}, output_seq_{};
  std::uint64_t now_{}, closed_ms_{}, acquired_ms_{}, assessed_ms_{}, health_until_{};
  std::uint8_t mode_{Motion::NONE};
  bool stopped_{}, active_{}, released_{}, pressed_{};
  Lease app_, permit_, candidate_;
  geometry_msgs::msg::Twist twist_;
  std::string reason_{"NO_OWNER"};
};

}  // namespace hn_device
