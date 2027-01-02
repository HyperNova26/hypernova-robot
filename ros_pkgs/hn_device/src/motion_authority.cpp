// SPDX-License-Identifier: Apache-2.0
#include "hn_device/authority.hpp"
#include "hn_device/grants.hpp"

#include <algorithm>
#include <charconv>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>

namespace hn_device {
namespace {
using namespace std::chrono_literals;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Info = rclcpp::MessageInfo;
constexpr auto velocity = "/sim/m3/cmd_vel";
constexpr auto diagnostics = "/sim/guard/diagnostics";

class Guard final : public rclcpp::Node {
public:
  Guard() : Node("motion_authority"), run_(run_id(*this)), auth_(run_) {
    output_ = create_publisher<Motion>(velocity, 1);
    approved_ = create_publisher<JointSample>("/sim/m3/joint_cmd", 1);
    health_ = create_subscription<Diagnostics>(diagnostics, 1,
      [this](const Diagnostics & d, const Info & info) { health(d, info); });
    device_ = create_subscription<Report>("/sim/m3/device", 1,
      [this](const Report & r, const Info & info) {
        if (r.run_id != run_) return;
        const auto now = now_ms();
        if (!sole_writer(*this, "/sim/m3/device", "hn_device", info) ||
            r.stamp_ms > now || r.stamp_ms < last_device_.stamp_ms) {
          last_device_.ready = false;
          if (auth_.owned()) block("DEVICE_LOST");
          return;
        }
        const bool gap = auth_.owned() && !device_ready(auth_.generation(), now);
        last_device_ = r;
        if (gap || (auth_.owned() && !device_ready(auth_.generation(), now))) block("DEVICE_LOST");
      });
    requests_ = create_subscription<Request>("/sim/m3/request", 20,
      [this](const Request & r, const Info & info) {
        if (r.run_id != run_) return;
        if (!sole_writer(*this, "/sim/m3/request", "m3_supervisor", info))
          return block("REQUEST_WRITER");
        const auto now = now_ms();
        if ((r.kind == Request::ACQUIRE_AUTO || r.kind == Request::ACQUIRE_TELEOP) &&
            !device_ready(r.generation, now)) return;
        auth_.request(r, now);
        if (r.kind == Request::STOP || (current_.mode != Motion::NONE && !auth_.owned())) {
          publish();
        } else if (current_.active && current_.twist != auth_.velocity()) {
          // Retire replies for an obsolete candidate immediately. Only the timer
          // may issue the replacement velocity.
          grants_.discard_pending();
        }
      });
    targets_ = create_subscription<JointSample>("/sim/m3/targets", 1,
      [this](const JointSample & sample, const Info & info) {
        if (!current_.active) return;
        const auto now = now_ms();
        if (!auth_.active_at(now)) return publish();
        if (!grants_.live(now)) return block("POLICY_EXPIRED");
        if (!sole_writer(*this, "/sim/m3/targets", "fake_walk", info))
          return block("UNAUTHORIZED_TARGET");
        if (!device_ready(auth_.generation(), now)) return block("DEVICE_LOST");
        // A reply can be in flight when a new candidate supersedes the old speed.
        if (sample.grant.twist != auth_.velocity() && sample.grant.seq <= current_.seq) return;
        if (!grants_.consume(sample, now)) return block("UNAUTHORIZED_TARGET");
        if (!valid_targets(sample)) return block("TARGET_LIMIT");
        approved_->publish(sample);
      });
    timer_ = create_wall_timer(20ms, [this] { publish(); });
  }

private:
  bool device_ready(uint32_t generation, uint64_t now) const {
    return last_device_.generation == generation && last_device_.ready &&
      last_device_.stamp_ms <= now && now - last_device_.stamp_ms < 100;
  }

  void health(const Diagnostics & d, const Info & info) {
    const auto now = now_ms();
    bool valid = d.status.size() == 1 && sole_writer(*this, diagnostics, "hn_motion_guard", info);
    bool stopped = false;
    uint64_t assessed = 0;
    if (valid) {
      const auto & s = d.status[0];
      valid = s.name == "hn_motion_guard/M1" && s.hardware_id == "SIM" &&
              s.level == s.OK && s.message == "READY";
      for (const auto & field : s.values) {
        if (field.key == "stop_confirmed") stopped = field.value == "true";
        if (field.key == "assessed_steady_ms") {
          const auto * end = field.value.data() + field.value.size();
          const auto result = std::from_chars(field.value.data(), end, assessed);
          valid &= result.ec == std::errc{} && result.ptr == end;
        }
      }
    }
    const auto & ros = d.header.stamp;
    const auto stamp = static_cast<int64_t>(ros.sec) * 1'000'000'000 + ros.nanosec;
    if (!valid || !assessed || ros.sec < 0 || ros.nanosec >= 1'000'000'000u ||
        stamp < last_stamp_) {
      auth_.health(false, false, now);
    } else if (stamp != last_stamp_) {
      // A repeated simulation tick cannot renew eligibility. Wall time of
      // receipt cannot replace the time at which M1 actually assessed health.
      last_stamp_ = stamp;
      auth_.health(true, stopped, assessed, now);
    }
    if (current_.active && !auth_.active_at(now)) publish();
  }

  void block(const std::string & reason) {
    auth_.block(reason, now_ms());
    publish();
  }

  void publish() {
    const auto now = now_ms();
    const bool active = auth_.active_at(now);
    if (auth_.owned()) {
      if (count_publishers(velocity) != 1 || count_publishers("/sim/m3/joint_cmd") != 1)
        auth_.block("OUTPUT_WRITER");
      else if (active && !grants_.live(now)) auth_.block("POLICY_EXPIRED");
      else if (!device_ready(auth_.generation(), now)) auth_.block("DEVICE_LOST");
    }
    auto next = auth_.tick(now);
    if (next.active) {
      next.expires_ms = std::min(next.expires_ms, last_device_.stamp_ms + 100);
      if (!grants_.observe(next, run_, now)) {
        auth_.block("INVALID_OUTPUT");
        next = auth_.tick(now);
      }
    }
    if (!next.active) grants_.clear();
    current_ = next;
    output_->publish(next);
  }

  const uint32_t run_;
  Authority auth_;
  Grants grants_;
  Motion current_;
  Report last_device_;
  int64_t last_stamp_{};
  rclcpp::Publisher<Motion>::SharedPtr output_;
  rclcpp::Publisher<JointSample>::SharedPtr approved_;
  rclcpp::Subscription<Diagnostics>::SharedPtr health_;
  rclcpp::Subscription<Report>::SharedPtr device_;
  rclcpp::Subscription<Request>::SharedPtr requests_;
  rclcpp::Subscription<JointSample>::SharedPtr targets_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace
}  // namespace hn_device

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hn_device::Guard>());
  rclcpp::shutdown();
  return 0;
}
