// SPDX-License-Identifier: Apache-2.0
// SIM-only policy stand-in. There is no raw control input or actuator interface.
#include "hn_device/sim.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace hn_device {
namespace {
using namespace std::chrono_literals;
using WalkCommand = hn_interfaces::msg::JointCommand;
constexpr char input[] = "/sim/m3/cmd_vel";
constexpr char authority[] = "motion_authority";

WalkCommand standing() {
  WalkCommand cmd;
  cmd.mode = WalkCommand::MODE_ACTIVE;
  auto & t = cmd.targets;
  // The policy groups joints by type, unlike IF-12's per-leg order.
  for (const std::string joint : {"hip", "thigh", "calf"}) {
    for (const std::string leg : {"FL", "FR", "RL", "RR"}) {
      t.name.push_back(leg + "_" + joint + "_joint");
      const float hip = leg[1] == 'L' ? 0.1f : -0.1f;
      const float thigh = leg[0] == 'F' ? 0.8f : 1.0f;
      t.position.push_back(joint == "hip" ? hip : joint == "thigh" ? thigh : -1.5f);
      t.velocity.push_back(0);
      t.effort.push_back(0);
      t.kp.push_back(25);
      t.kd.push_back(0.5f);
    }
  }
  return cmd;
}

// Parse before subscribing so a file read cannot stall the expiry timer.
std::vector<WalkCommand> load_trace(const std::string & path) {
  std::vector<WalkCommand> rows;
  if (path.empty()) return rows;
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open trace_path");
  std::string line;
  while (std::getline(file, line)) {
    std::istringstream row(line);
    std::size_t step;
    if (!(row >> step) || step != rows.size()) throw std::runtime_error("discontinuous trace");
    auto cmd = standing();
    auto & t = cmd.targets;
    for (std::size_t i = 0; i < t.name.size(); ++i) {
      std::string name;
      float q, dq;  // Measurements are not policy targets.
      if (!(row >> name >> t.position[i] >> t.velocity[i] >> t.effort[i] >>
            t.kp[i] >> t.kd[i] >> q >> dq) || name != t.name[i] ||
          !std::isfinite(q) || !std::isfinite(dq) || !std::isfinite(t.position[i]) ||
          t.velocity[i] != 0 || t.effort[i] != 0 || t.kp[i] != 25 || t.kd[i] != 0.5f)
        throw std::runtime_error("invalid M2 joint sample at step " + std::to_string(step));
    }
    if (!(row >> std::ws).eof()) throw std::runtime_error("extra trace data");
    rows.push_back(std::move(cmd));
  }
  if (!file.eof() || rows.empty()) throw std::runtime_error("empty or unreadable trace");
  return rows;
}
}  // namespace

class FakeWalk final : public rclcpp::Node {
 public:
  FakeWalk() : Node("fake_walk", rclcpp::NodeOptions().enable_rosout(false)
      .start_parameter_services(false).start_parameter_event_publisher(false)),
      trace_(load_trace(declare_parameter<std::string>("trace_path", ""))) {
    state_.run_id = run_id(*this);
    state_.reason = "IDLE";
    const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    reports_ = create_publisher<Report>("/sim/m3/walk", qos);
    targets_ = create_publisher<JointSample>("/sim/m3/targets", qos);
    grants_ = create_subscription<Motion>(input, qos,
      [this](const Motion & m, const rclcpp::MessageInfo & info) { receive(m, info); });
    watchdog_ = create_wall_timer(5ms, [this] { check_expiry(); });
    heartbeat_ = create_wall_timer(10ms, [this] {
      check_expiry();
      state_.stamp_ms = now_ms();
      reports_->publish(state_);
    });
  }

 private:
  void stop(const std::string & reason, bool revoke) {
    state_.active = false;
    state_.twist = geometry_msgs::msg::Twist{};
    state_.reason = reason;
    if (revoke) revoked_ = state_.generation;
  }

  void reject(const char * reason) {
    ++state_.rejected;
    stop(reason, true);
  }

  void check_expiry() {
    if (!state_.active) return;
    if (now_ms() >= expires_) {
      stop("EXPIRED", true);
    } else if (!sole_writer(*this, input, authority, writer_)) {
      if (count_publishers(input) == 0) stop("EXPIRED", true);
      else reject("WRITER");
    }
  }

  void receive(const Motion & m, const rclcpp::MessageInfo & info) {
    check_expiry();
    if (!sole_writer(*this, input, authority, info)) return reject("WRITER");
    if (m.run_id != state_.run_id) return reject("RUN_ID");
    // A stop wins even over a duplicate sequence. It never lowers the high-water mark.
    if (!m.active && m.mode == Motion::NONE) {
      state_.generation = std::max(m.generation, state_.generation);
      state_.seq = std::max(m.seq, state_.seq);
      return stop("IDLE", true);
    }
    // Authority::tick numbers all decisions in the run, including waits and stops.
    if (m.generation <= revoked_ || m.generation < state_.generation ||
        m.seq <= state_.seq || m.issued_ms < issued_) return reject("REPLAY");
    if ((m.mode != Motion::AUTO && m.mode != Motion::TELEOP) ||
        (m.generation == state_.generation && m.mode != mode_)) return reject("MODE");
    if (!m.issued_ms || m.issued_ms > now_ms()) return reject("INVALID_MOTION");
    state_.generation = m.generation;
    state_.seq = m.seq;
    mode_ = m.mode;
    issued_ = m.issued_ms;
    if (!m.active) return stop("WAITING", false);
    if (!valid_motion(m, state_.run_id, now_ms())) return reject("INVALID_MOTION");
    if (!trace_.empty() && next_ == trace_.size()) {
      ++state_.rejected;
      return stop("TRACE_EOF", false);
    }

    JointSample out;
    out.grant = m;
    out.command = trace_.empty() ? nominal_ : trace_[next_];
    out.sampled_ms = now_ms();
    if (out.sampled_ms >= m.expires_ms) return reject("EXPIRED");
    // Forward raw policy proposals unchanged. The guard and device each check their bounds.
    targets_->publish(out);
    if (!trace_.empty()) ++next_;
    writer_ = info;
    expires_ = m.expires_ms;
    state_.active = true;
    state_.twist = m.twist;
    state_.reason = "ACTIVE";
    ++state_.accepted;
    ++state_.applied;
  }

  const WalkCommand nominal_ = standing();
  const std::vector<WalkCommand> trace_;
  std::size_t next_{};
  Report state_;
  std::uint32_t revoked_{};
  std::uint8_t mode_{Motion::NONE};
  std::uint64_t issued_{}, expires_{};
  rclcpp::MessageInfo writer_;
  rclcpp::Publisher<Report>::SharedPtr reports_;
  rclcpp::Publisher<JointSample>::SharedPtr targets_;
  rclcpp::Subscription<Motion>::SharedPtr grants_;
  rclcpp::TimerBase::SharedPtr watchdog_, heartbeat_;
};
}  // namespace hn_device

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<hn_device::FakeWalk>());
  } catch (const std::exception & error) {
    std::cerr << "fake_walk: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
