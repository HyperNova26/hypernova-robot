// SPDX-License-Identifier: Apache-2.0
// SIM only. GuardedSimNav requires both the original Twist and its timed decision.
#include "hn_device/authority.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <stdexcept>
#include <string>

#include <hn_sim_interfaces/msg/guard_assessment.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

namespace {
using namespace std::chrono_literals;
using hn_device::Motion;
using hn_device::Request;
using Twist = geometry_msgs::msg::Twist;
using Candidate = geometry_msgs::msg::TwistStamped;
using Health = hn_sim_interfaces::msg::GuardAssessment;
using Info = rclcpp::MessageInfo;
constexpr auto control = "/sim/m5/request";
constexpr auto eligible = "/sim/guard/assessment";
constexpr auto nav = "/cmd_vel_nav";
constexpr auto final_topic = "/cmd_vel";
constexpr auto decision = "/sim/m5/decision";

volatile std::sig_atomic_t stop_requested = 0;
void request_stop(int) { stop_requested = 1; }

uint64_t now_ms() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

uint64_t number(const std::string & text) {
  uint64_t value{};
  const auto end = text.data() + text.size();
  const auto r = std::from_chars(text.data(), end, value);
  return r.ec == std::errc{} && r.ptr == end ? value : 0;
}

uint32_t sim_run(rclcpp::Node & node) {
  auto env = [](const char * name) {
    const auto value = std::getenv(name);
    return std::string(value ? value : "");
  };
  const auto domain = number(env("ROS_DOMAIN_ID"));
  const auto run = node.declare_parameter<int64_t>("run_id", 0);
  if (env("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" || !env("ROS_STATIC_PEERS").empty() ||
      domain == 0 || domain > 232 || run <= 0 || run > UINT32_MAX ||
      node.get_parameter("use_sim_time").as_bool())
    throw std::invalid_argument("guard_nav requires a localhost SIM domain and a fresh run_id");
  for (const auto topic : {control, eligible, nav, final_topic, decision})
    if (node.get_node_topics_interface()->resolve_topic_name(topic) != topic)
      throw std::invalid_argument("M5 SIM endpoints cannot be remapped");
  return static_cast<uint32_t>(run);
}

int64_t stamp(const builtin_interfaces::msg::Time & t) {
  if (t.sec < 0 || t.nanosec >= 1'000'000'000u) return -1;
  return static_cast<int64_t>(t.sec) * 1'000'000'000 + t.nanosec;
}

class Guard final : public rclcpp::Node {
public:
  Guard() : Node("hn_motion_guard", rclcpp::NodeOptions().start_parameter_services(false)),
    run_(sim_run(*this)), authority_(run_) {
    out_ = create_publisher<Twist>(final_topic, 1);
    report_ = create_publisher<Motion>(decision, 10);
    health_ = create_subscription<Health>(eligible, 1, [this](const Health & d, const Info & info) {
      const auto now = now_ms();
      // The v1 monitor evaluates the same safety conditions for both modes.
      // A repeated SIM tick cannot extend the original monotonic deadline.
      const bool valid = d.version == Health::VERSION && d.sim_time_ns > 0 &&
        d.sim_time_ns < (1ULL << 31) * 1'000'000'000 &&
        d.sim_time_ns >= static_cast<uint64_t>(clock_) && d.assessed_steady_ms &&
        d.assessed_steady_ms >= assessed_ms_ && d.assessed_steady_ms <= now &&
        now - d.assessed_steady_ms < 120 && writer(eligible, "guard_monitor", &info);
      if (!valid || d.held || d.estop_latched || !d.auto_eligible || !d.teleop_eligible) {
        if (valid) {
          clock_ = static_cast<int64_t>(d.sim_time_ns);
          assessed_ms_ = d.assessed_steady_ms;
        }
        authority_.health(false, false, now);
      } else if (d.sim_time_ns > static_cast<uint64_t>(clock_)) {
        clock_ = static_cast<int64_t>(d.sim_time_ns);
        assessed_ms_ = d.assessed_steady_ms;
        authority_.health(true, d.stop_confirmed, assessed_ms_, now);
      }
      if (current_.active && !authority_.active_at(now)) publish();
    });
    request_ = create_subscription<Request>(control, 32, [this](const Request & r, const Info & info) {
      if (r.run_id != run_) return;
      if (!writer(control, "hn_patrol", &info)) return block("REQUEST_WRITER");
      if (r.kind == Request::NAV) return block("DIRECT_NAV");
      const auto previous = authority_.generation();
      authority_.request(r, now_ms());
      if (authority_.generation() != previous) {
        // A new FollowPath starts only after the previous action has terminated.
        // Reject any queued velocity stamped before this handoff.
        last_nav_ = clock_;
        automatic_ = r.kind == Request::ACQUIRE_AUTO;
      }
      if (r.kind == Request::STOP || (current_.mode && !authority_.owned())) publish();
    });
    nav_ = create_subscription<Candidate>(nav, 1, [this](const Candidate & c, const Info & info) {
      if (!authority_.owned() || !automatic_) return;
      if (!writer(nav, "controller_server", &info)) return block("NAV_WRITER");
      const auto t = stamp(c.header.stamp);
      if (t <= last_nav_) return;
      if (t > clock_ + 100'000'000 || clock_ - t >= 200'000'000)
        return block("NAV_STAMP");
      last_nav_ = t;
      Request r;
      r.run_id = run_;
      r.generation = authority_.generation();
      r.kind = Request::NAV;
      r.seq = ++seq_;
      const auto now = now_ms();
      const auto age = std::max<int64_t>(0, clock_ - t) / 1'000'000;
      r.issued_ms = now - age;
      r.twist = c.twist;
      authority_.request(r, now);
      if (!authority_.owned()) publish();
    });
    timer_ = create_wall_timer(20ms, [this] { publish(); });
  }

private:
  bool writer(const char * topic, const char * name, const Info * info = nullptr) const {
    const auto endpoints = get_publishers_info_by_topic(topic);
    if (endpoints.size() != 1 || endpoints.front().node_name() != name ||
        endpoints.front().node_namespace() != "/") return false;
    const auto & gid = endpoints.front().endpoint_gid();
    return !info || std::equal(gid.begin(), gid.end(), info->get_rmw_message_info().publisher_gid.data);
  }

  void block(const char * reason) {
    authority_.block(reason, now_ms());
    publish();
  }

  void publish() {
    const auto now = now_ms();
    if (authority_.owned()) {
      const auto receivers = get_subscriptions_info_by_topic(final_topic);
      const auto leases = get_subscriptions_info_by_topic(decision);
      const auto paired = std::count_if(leases.begin(), leases.end(), [](const auto & endpoint) {
        return endpoint.node_name() == "hn_sim_nav" && endpoint.node_namespace() == "/";
      });
      if (receivers.size() != 1 || receivers.front().node_name() != "hn_sim_nav" ||
          receivers.front().node_namespace() != "/" || !writer(final_topic, "hn_motion_guard") ||
          paired != 1 || !writer(decision, "hn_motion_guard") ||
          !writer(control, "hn_patrol") || !writer(eligible, "guard_monitor") ||
          (automatic_ && !writer(nav, "controller_server")))
        authority_.block("GRAPH", now);
    }
    current_ = authority_.tick(now);
    if (current_.active && !(std::abs(current_.twist.angular.z) <= 1.0)) {
      authority_.block("SIM_LIMIT", now);
      current_ = authority_.tick(now);
    }
    out_->publish(current_.twist);
    report_->publish(current_);
  }

  const uint32_t run_;
  hn_device::Authority authority_;
  int64_t clock_{}, last_nav_{};
  uint64_t assessed_ms_{};
  uint32_t seq_{};
  bool automatic_{};
  Motion current_;
  rclcpp::Publisher<Twist>::SharedPtr out_;
  rclcpp::Publisher<Motion>::SharedPtr report_;
  rclcpp::Subscription<Request>::SharedPtr request_;
  rclcpp::Subscription<Health>::SharedPtr health_;
  rclcpp::Subscription<Candidate>::SharedPtr nav_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv) {
  // A signal can otherwise invalidate the ROS context midway through the
  // graph checks in writer(). Finish the current callback before shutdown.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  {
    auto guard = std::make_shared<Guard>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(guard);
    while (!stop_requested && rclcpp::ok()) executor.spin_once(20ms);
  }
  rclcpp::shutdown();
  return 0;
}
