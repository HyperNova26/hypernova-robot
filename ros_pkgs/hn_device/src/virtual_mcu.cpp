// SPDX-License-Identifier: Apache-2.0
// SIM only. IF-12 frames stay in ROS, and joint feedback is a position echo.
#include "hn_device/sim.hpp"

#include <array>
#include <chrono>
#include <memory>
#include <stdexcept>

#include <hn_receiver.h>
#include <hn_sim_guard.h>
#include <std_msgs/msg/string.hpp>

namespace hn_device {
namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Group = std::array<hn_frame, HN_LEGS>;
using Injection = std_msgs::msg::String;
using Info = rclcpp::MessageInfo;

class VirtualMcu final : public rclcpp::Node {
public:
  VirtualMcu() : Node("virtual_mcu"), run_(run_id(*this)) {
    if (!hn_bind_checked(&rx_, identity(run_, 1), 1000, hn_sim_targets_valid))
      throw std::runtime_error("invalid SIM identity");
    const auto wire = rclcpp::QoS(64).reliable();
    feedback_ = create_publisher<Frame>("/sim/m3/rx", wire);
    reports_ = create_publisher<Report>("/sim/m3/mcu", 10);
    tx_ = create_subscription<Frame>("/sim/m3/tx", wire,
      [this](const Frame & frame, const Info & info) {
        if (sole_writer(*this, "/sim/m3/tx", "hn_device", info)) transmit(unpack(frame));
        else ++rejected_;
      });
    bind_ = create_subscription<Request>("/sim/m3/bind", 10,
      [this](const Request & request, const Info & info) {
        if (sole_writer(*this, "/sim/m3/bind", "m3_supervisor", info)) bind(request);
        else ++rejected_;
      });
    inject_ = create_subscription<Injection>("/sim/m3/inject", 10,
      [this](const Injection & msg, const Info & info) {
        if (sole_writer(*this, "/sim/m3/inject", "m3_supervisor", info)) inject(msg.data);
        else ++rejected_;
      });
    timer_ = create_wall_timer(5ms, [this] { tick(); });
  }

private:
  std::uint32_t uptime() const {
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start_);
    return static_cast<std::uint32_t>(1000 + elapsed.count());
  }

  void bind(const Request & r) {
    const auto now = now_ms();
    if ((r.kind != Request::ACQUIRE_AUTO && r.kind != Request::ACQUIRE_TELEOP) ||
        r.run_id != run_ || !r.seq || !r.issued_ms || r.issued_ms > now || now - r.issued_ms > 200 ||
        r.generation <= rx_.identity.generation || rx_.active || rx_.ready ||
        mode_ == "estop" || mode_ == "axis_fault") {
      ++rejected_;
      return;
    }
    // Only the local test supervisor can establish a new session. No wire command can.
    reverse_count_ = 0;
    if (!hn_bind_checked(&rx_, identity(run_, r.generation), uptime(), hn_sim_targets_valid)) {
      ++rejected_;
      reason_ = "BIND_FAILED";
      return;
    }
    reason_ = "BOUND";
  }

  void inject(const std::string & mode) {
    if (mode == "invalid_feedback") {
      invalid_once_ = true;
      return;
    }
    if (mode == "replay") {
      if (!have_applied_) {
        ++rejected_;
        reason_ = "NO_REPLAY";
        return;
      }
      for (const auto & frame : applied_) deliver(frame);
      return;
    }
    if (mode != "clear" && mode != "drop_part" && mode != "corrupt" &&
        mode != "duplicate" && mode != "reverse" && mode != "silent" && mode != "drop_commands" &&
        mode != "estop" && mode != "axis_fault") {
      ++rejected_;
      return;
    }
    reverse_count_ = 0;
    mode_ = mode;
    if (mode == "estop" || mode == "axis_fault") {
      hn_block(&rx_);
      reason_ = mode == "estop" ? "ESTOP" : "AXIS_FAULT";
    }
    // Clearing the stimulus never rebinds the receiver or reapplies a group.
  }

  void reject(hn_result result) {
    ++rejected_;
    switch (result) {
      case HN_BAD_FRAME: reason_ = "BAD_FRAME"; break;
      case HN_SESSION: reason_ = "SESSION"; break;
      case HN_ORDER: reason_ = "ORDER"; break;
      case HN_DEADLINE: reason_ = rx_.bound ? "DEADLINE" : "EXPIRED"; break;
      case HN_MIXED: reason_ = "MIXED"; break;
      case HN_CLOCK: reason_ = "CLOCK"; break;
      case HN_DIRECTION: reason_ = "DIRECTION"; break;
      case HN_BLOCKED: break;  // Preserve the cause of the original stop.
      case HN_OK: break;
    }
  }

  void deliver(const hn_frame & frame) {
    const bool was_bound = rx_.bound;
    const auto result = hn_receive(&rx_, &frame, uptime());
    if (result != HN_OK) {
      reject(result);
      if (was_bound && result == HN_BLOCKED) reason_ = "TARGET_LIMIT";
      return;
    }
    hn_message m{};
    if (!hn_decode(&frame, &m)) return;
    if (m.kind == HN_STOP) {
      reason_ = "STOP";
      reverse_count_ = 0;
    } else if (m.kind == HN_CMD) {
      incoming_[m.part] = frame;
      if (m.part == HN_LEGS - 1 && rx_.ready) queued_ = incoming_;
    }
  }

  void transmit(hn_frame frame) {
    hn_message m{};
    if (!hn_decode(&frame, &m) || m.kind != HN_CMD) {
      deliver(frame);  // Never delay STOP behind a simulated fragment fault.
      return;
    }
    if (mode_ == "drop_commands" || (mode_ == "drop_part" && m.part == 1)) return;
    if (mode_ == "reverse") {
      if (m.part == 0) reverse_count_ = 0;
      if (m.part != reverse_count_) {
        reverse_count_ = 0;
        reject(HN_ORDER);
        return;
      }
      reversed_[reverse_count_++] = frame;
      if (reverse_count_ == HN_LEGS) {
        reverse_count_ = 0;
        for (auto it = reversed_.rbegin(); it != reversed_.rend(); ++it) deliver(*it);
      }
      return;
    }
    if (mode_ == "corrupt" && m.part == HN_LEGS - 1) frame.data[HN_LEN - 1] ^= 1;
    deliver(frame);
    if (mode_ == "duplicate" && m.part == 1) deliver(frame);
  }

  void tick() {
    const auto t = uptime();
    if (rx_.bound) {
      const auto result = hn_tick(&rx_, t);
      if (result != HN_OK) {
        reject(result);
      } else if (rx_.ready && hn_apply(&rx_, t)) {
        applied_ = queued_;
        have_applied_ = true;
        reason_ = "APPLIED";
        for (std::size_t i = 0; i < q_.size(); ++i) q_[i] = rx_.output[i].q_mrad;
      }
    }
    if (++ticks_ % 2 == 0) publish(t);
  }

  void send(const hn_message & m) {
    hn_frame frame{};
    if (hn_encode(&m, &frame)) feedback_->publish(pack(frame));
    else reject(HN_BAD_FRAME);
  }

  void publish(std::uint32_t t) {
    Report report;
    report.run_id = run_;
    report.generation = rx_.identity.generation;
    report.seq = ++seq_;
    report.stamp_ms = now_ms();
    report.accepted = rx_.accepted;
    report.applied = rx_.applied;
    report.rejected = rejected_;
    report.active = rx_.active;
    report.reason = reason_;
    reports_->publish(report);
    if (mode_ == "silent") return;

    hn_message status{};
    status.identity = rx_.identity;
    status.kind = HN_STATUS;
    status.seq = seq_;
    auto & s = status.body.status;
    s.mcu_ms = t;
    s.accepted = rx_.accepted;
    s.applied = rx_.applied;
    s.rejection = rx_.rejection;
    s.valid = HN_ESTOP | HN_CONTACTOR | HN_DOCKED | HN_CHARGING | HN_VMOT | HN_BATTERY;
    s.flags = mode_ == "estop" ? HN_ESTOP : HN_CONTACTOR;
    s.bus_mv = mode_ == "estop" ? 0 : 23000;
    s.battery_permille = 800;
    send(status);
    for (std::uint8_t leg = 0; leg < HN_LEGS; ++leg) {
      hn_message fb{};
      fb.identity = rx_.identity;
      fb.kind = HN_FB;
      fb.seq = seq_;
      fb.part = leg;
      fb.body.fb.mcu_ms = t;
      fb.body.fb.valid = 7;
      if (leg == 0 && invalid_once_) {
        fb.body.fb.valid = 6;  // FL hip unobserved for just one 10 ms sample, no fault code.
        invalid_once_ = false;
      }
      for (unsigned joint = 0; joint < 3; ++joint) {
        const auto slot = 3 * leg + joint;
        auto & axis = fb.body.fb.axes[joint];
        axis.q_mrad = q_[slot];
        axis.temp_deci_c = 250;
        axis.fault = mode_ == "axis_fault" && slot == 0 ? 1 : 0;
      }
      send(fb);
    }
  }

  const std::uint32_t run_;
  const Clock::time_point start_{Clock::now()};
  hn_receiver rx_{};
  std::array<std::int16_t, HN_AXES> q_{
    100, 800, -1500, -100, 800, -1500, 100, 1000, -1500, -100, 1000, -1500};
  Group incoming_{}, queued_{}, applied_{}, reversed_{};
  bool have_applied_{};
  bool invalid_once_{};
  std::size_t reverse_count_{};
  std::uint32_t seq_{}, ticks_{}, rejected_{};
  std::string mode_{"clear"}, reason_{"BOUND"};
  rclcpp::Publisher<Frame>::SharedPtr feedback_;
  rclcpp::Publisher<Report>::SharedPtr reports_;
  rclcpp::Subscription<Frame>::SharedPtr tx_;
  rclcpp::Subscription<Request>::SharedPtr bind_;
  rclcpp::Subscription<Injection>::SharedPtr inject_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace
}  // namespace hn_device

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hn_device::VirtualMcu>());
  rclcpp::shutdown();
  return 0;
}
