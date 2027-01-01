// SPDX-License-Identifier: Apache-2.0
#include "hn_motion_guard/model.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <hn_interfaces/msg/device_fault.hpp>
#include <hn_interfaces/msg/localization_status.hpp>
#include <hn_interfaces/msg/locomotion_status.hpp>
#include <hn_interfaces/msg/robot_state.hpp>
#ifdef HN_BUILD_M5
#include "hn_motion_guard/localization_review.hpp"
#include <stdexcept>
#include <hn_sim_interfaces/msg/guard_assessment.hpp>
#endif
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace hn_motion_guard {
namespace {
using namespace std::chrono_literals;
using S = Source;
using Clock = rosgraph_msgs::msg::Clock;
using Odom = nav_msgs::msg::Odometry;
using TF = tf2_msgs::msg::TFMessage;
using Locomotion = hn_interfaces::msg::LocomotionStatus;
using Localization = hn_interfaces::msg::LocalizationStatus;
using Fault = hn_interfaces::msg::DeviceFault;
using Robot = hn_interfaces::msg::RobotState;
using Validity = hn_interfaces::msg::Validity;
using Battery = sensor_msgs::msg::BatteryState;
using Cloud = sensor_msgs::msg::PointCloud2;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;

Time steady_now() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
Time stamp(const builtin_interfaces::msg::Time & t) {
  if (t.sec < 0 || t.nanosec >= 1'000'000'000u) return -1;
  return static_cast<Time>(t.sec) * 1'000'000'000 + t.nanosec;
}
template<class Vector>
bool finite_xyz(const Vector & v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
bool rotation_ok(const geometry_msgs::msg::Quaternion & q) {
  return std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) < 1e-3;
}
uint8_t validity(Quality q) {
  switch (q) {
    case Quality::Current: return Validity::VALID;
    case Quality::Missing: return Validity::UNAVAILABLE;
    case Quality::Stale: return Validity::STALE;
    case Quality::Invalid: return Validity::INVALID;
  }
  return Validity::INVALID;
}
bool expected_axes(const Fault & m) {
  static const auto expected = [] {
    std::set<std::string> axes;
    for (const std::string leg : {"FL", "FR", "RL", "RR"})
      for (const auto part : {"hip", "thigh", "calf"})
        axes.insert(leg + "_" + part + "_joint");
    return axes;
  }();
  return m.motor_fault_codes.size() == expected.size() &&
    m.joint_names.size() == expected.size() &&
    std::set<std::string>(m.joint_names.begin(), m.joint_names.end()) == expected;
}
const char * boolean(bool value) { return value ? "true" : "false"; }
}  // namespace

// Single-threaded executor. Only shadow observations are published, never control topics.
class Monitor final : public rclcpp::Node {
 public:
  Monitor() : Node("hn_motion_guard", rclcpp::NodeOptions().enable_rosout(false)
      .start_parameter_services(false).start_parameter_event_publisher(false)) {
    const auto sticky = rclcpp::QoS(1).reliable().transient_local();
    watch<Clock>("/clock", rclcpp::ClockQoS(), [this](const Clock & m) {
      const auto t = stamp(m.clock);
      const auto now = steady_now();
      const bool reset = t < inputs_.at(S::Clock).stamp ||
        inputs_.quality(S::Clock, now) != Quality::Current;
      if (reset) {
        scans_.clear();
        poses_.clear();
      }
      inputs_.clock(t, now);
    });
    watch<TF>("/tf_static", sticky, [this](const TF & m) { transforms(m, true); });
    watch<TF>("/tf", 10, [this](const TF & m) { transforms(m, false); });
    watch<Odom>("/odom", 10, [this](const Odom & m) {
      const auto & v = m.twist.twist;
      const bool valid = m.header.frame_id == "odom" && m.child_frame_id == "trunk" &&
        finite_xyz(v.linear) && finite_xyz(v.angular);
      if (inputs_.odometry(stamp(m.header.stamp), steady_now(), valid,
                          v.linear.x, v.linear.y, v.angular.z) && valid)
        robot_.twist = v;
    });
    watch<Odom>("/localization/odometry", 10, [this](const Odom & m) {
      const auto & p = m.pose.pose;
      const auto t = stamp(m.header.stamp);
      const bool valid = m.header.frame_id == "pair360_map" && m.child_frame_id == "mlx_lidar" &&
        finite_xyz(p.position) && rotation_ok(p.orientation);
      if (inputs_.record(S::LidarPose, t, steady_now(), valid) && valid) {
        tf2::Transform lidar;
        tf2::fromMsg(p, lidar);
        pair_pose(t, lidar, true);
      }
    });
    // SimNav publishes a volatile status. Requesting durable history here disconnects it.
    watch<Localization>("/localization/status", 10, [this](const Localization & m) {
      const bool fresh = inputs_.record(S::Localization, stamp(m.header.stamp),
        steady_now(), m.header.frame_id == "pair360_map");
      if (fresh || m.status != Localization::STATUS_TRACKING) {
        robot_.localization_status = m.status;
        inputs_.tracking = m.status == Localization::STATUS_TRACKING;
      }
    });
    watch<Locomotion>("/locomotion/status", sticky, [this](const Locomotion & m) {
      // header.stamp may be system time, even when the simulation is paused.
      const auto t = m.sim_time_s;
      const Time ns = std::isfinite(t) && t >= 0 && t < 2147483648.0 ?
        std::llround(t * 1e9) : -1;
      const bool safe = (m.code == Locomotion::CODE_STANDING ||
        m.code == Locomotion::CODE_WALKING) && m.severity == Locomotion::SEVERITY_OK;
      if (inputs_.record(S::Locomotion, ns, steady_now()) || !safe) {
        inputs_.locomotion_ok = safe;
        locomotion_code_ = m.code;
        severity_ = m.severity;
      }
    });
    watch<Fault>("/sw/device/fault", sticky, [this](const Fault & m) {
      const bool valid = expected_axes(m);
      const bool connected = m.mcu_link == Fault::LINK_CONNECTED;
      const bool ok = valid && !m.emergency && std::all_of(m.motor_fault_codes.begin(),
        m.motor_fault_codes.end(), [](uint32_t code) { return code == 0; });
      const bool fresh = inputs_.record(S::Device, stamp(m.header.stamp), steady_now(), valid);
      if (fresh || m.estop_pressed) inputs_.estop = m.estop_pressed;
      if (fresh || !connected || !ok) {
        mcu_link_ = m.mcu_link;
        inputs_.link_connected = connected;
        inputs_.device_ok = ok;
      }
    });
    watch<Battery>("/sw/device/battery", sticky, [this](const Battery & m) {
      const bool valid = m.present && m.percentage >= 0.0f && m.percentage <= 1.0f;
      if (inputs_.record(S::Battery, stamp(m.header.stamp), steady_now(), valid) && valid)
        battery_ = m.percentage;
    });
    watch<Cloud>("/lidar/points", rclcpp::SensorDataQoS(), [this](const Cloud & m) {
      scan(m, true);
    });
    watch<Cloud>("/lidar/obstacle_points", rclcpp::SensorDataQoS(), [this](const Cloud & m) {
      scan(m, false);
    });
    robot_.run_target.value = hn_interfaces::msg::RunTarget::SIM;
    robot_.header.frame_id = "pair360_map";
    state_ = create_publisher<Robot>("/sim/guard/robot_state", 1);
#ifdef HN_BUILD_M5
    const auto fd = declare_parameter<int64_t>("recovery_fd", -1);
    if (fd != -1) {
      if (fd < 3 || fd > std::numeric_limits<int>::max() || !review_channel(static_cast<int>(fd)))
        throw std::invalid_argument("expected a private SIM recovery socket pair");
      recovery_fd_ = static_cast<int>(fd);
    }
    assessment_ = create_publisher<Assessment>("/sim/guard/assessment", 1);
#endif
    diagnostics_ = create_publisher<Diagnostics>("/sim/guard/diagnostics", 1);
    timer_ = create_wall_timer(20ms, [this]() { tick(); });
  }

 private:
  template<class Message, class Callback>
  void watch(const char * topic, const rclcpp::QoS & qos, Callback callback) {
    // A fault or clock reset may clear within one 20 ms reporting period.
    subscriptions_.push_back(create_subscription<Message>(topic, qos,
      [this, callback = std::move(callback)](const Message & msg) {
#ifdef HN_BUILD_M5
        // A new measurement must not hide an expired source during review.
        if (recovery_fd_ >= 0 && decision_.held) assess(steady_now());
#endif
        callback(msg);
#ifdef HN_BUILD_M5
        if (recovery_fd_ >= 0 && decision_.held) return assess(steady_now());
#endif
        if (decision_.auto_eligible || inputs_.estop) assess(steady_now());
      }));
  }

  static bool cloud_ok(const Cloud & m) {
    // SimNav uses three float32 XYZ fields. Empty obstacle output is valid on flat ground.
    for (const auto * field : {"x", "y", "z"}) {
      if (std::none_of(m.fields.begin(), m.fields.end(), [&](const auto & f) {
          return f.name == field && f.count == 1 &&
            f.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
            static_cast<size_t>(f.offset) + sizeof(float) <= m.point_step;
        })) return false;
    }
    return m.header.frame_id == "mlx_lidar" && m.height > 0 && m.point_step >= 12 &&
      m.row_step >= static_cast<std::size_t>(m.width) * m.point_step &&
      m.data.size() == static_cast<std::size_t>(m.row_step) * m.height;
  }

  void scan(const Cloud & m, bool raw) {
    const auto t = stamp(m.header.stamp);
    if (!cloud_ok(m) || (raw && m.width == 0)) {
      inputs_.record(S::Scan, t, steady_now(), false);
      return;
    }
    // Match by measurement stamp in either DDS arrival order. An unpaired cloud
    // cannot refresh the last complete observation.
    auto & pair = scans_[t];
    pair |= raw ? 1 : 2;
    if (pair == 3) {
      inputs_.record(S::Scan, t, steady_now());
      scans_.erase(scans_.begin(), scans_.upper_bound(t));
    }
    while (scans_.size() > 8) scans_.erase(scans_.begin());
  }

  struct PosePair {
    std::optional<tf2::Transform> body, lidar;
  };

  void pair_pose(Time t, const tf2::Transform & pose, bool lidar) {
    if (!inputs_.map_transform) return;
    auto & pair = poses_[t];
    (lidar ? pair.lidar : pair.body) = pose;
    if (pair.body && pair.lidar) {
      // SimNav derives both poses from the same state at the same SIM stamp.
      // 1 mm and 1 mrad are numerical tolerances for that SIM identity only.
      const auto expected = map_odom_ * *pair.body * trunk_lidar_;
      const bool aligned = expected.getOrigin().distance(pair.lidar->getOrigin()) <= 1e-3 &&
        expected.getRotation().angleShortestPath(pair.lidar->getRotation()) <= 1e-3;
      if (inputs_.record(S::PosePair, t, steady_now(), aligned) && aligned)
        odom_body_ = *pair.body;
      poses_.erase(poses_.begin(), poses_.upper_bound(t));
    }
    while (poses_.size() > 16) poses_.erase(poses_.begin());
  }

  void transforms(const TF & msg, bool is_static) {
    for (const auto & tf : msg.transforms) {
      const bool mount = is_static && tf.child_frame_id == "mlx_lidar";
      if (!mount && tf.child_frame_id != (is_static ? "odom" : "trunk")) continue;
      const auto & tr = tf.transform;
      const bool valid = tf.header.frame_id == (mount ? "trunk" : is_static ? "pair360_map" : "odom") &&
        finite_xyz(tr.translation) && rotation_ok(tr.rotation);
      if (is_static) {
        auto & available = mount ? have_mount_ : have_map_;
        auto & transform = mount ? trunk_lidar_ : map_odom_;
        tf2::Transform incoming;
        if (valid) tf2::fromMsg(tr, incoming);
        if (available && (!valid || !(transform == incoming))) {
          poses_.clear();
          inputs_.samples[index(S::PosePair)] = {};
        }
        if (valid) transform = incoming;
        available = valid;
        inputs_.map_transform = have_mount_ && have_map_;
      } else if (inputs_.record(S::BodyTF, stamp(tf.header.stamp), steady_now(), valid) && valid) {
        tf2::Transform body;
        tf2::fromMsg(tr, body);
        pair_pose(stamp(tf.header.stamp), body, false);
      }
    }
  }

  void assess(Time now) {
    const auto next = evaluate(decision_, inputs_, now);
#ifdef HN_BUILD_M5
    if (recovery_fd_ >= 0) review_.observe(decision_, next, inputs_, now);
#endif
    if (next.held && !decision_.held) hold_cause_ = next.reason;
    if (next.reason == "ESTOP") hold_cause_ = "ESTOP";
    decision_ = next;
  }

  void tick() {
#ifdef HN_BUILD_M5
    const auto requested = recovery_fd_ < 0 ? 0 : receive_review(recovery_fd_);
#endif
    const auto now = steady_now();
    assess(now);
#ifdef HN_BUILD_M5
    if (requested && review_.confirm(requested, decision_, inputs_, now)) hold_cause_.clear();
#endif
    const auto & d = decision_;
    const auto time_ns = std::max<Time>(0, inputs_.at(S::Clock).stamp);
    robot_.header.stamp = rclcpp::Time(time_ns);
    const auto quality = [&](S s) { return inputs_.quality(s, now); };
    auto & pose = robot_.pose_validity.value;
    pose = inputs_.map_transform ? Validity::VALID : Validity::UNAVAILABLE;
    for (auto s : {S::Localization, S::LidarPose, S::BodyTF, S::PosePair}) {
      if (quality(s) != Quality::Current) pose = validity(quality(s));
    }
    if (pose == Validity::VALID && !inputs_.tracking) pose = Validity::INVALID;
    if (pose == Validity::VALID) {
      const auto body = map_odom_ * odom_body_;
      tf2::toMsg(body, robot_.pose);
    }
    robot_.twist_validity.value = validity(quality(S::Odom));
    robot_.motors_validity.value = validity(quality(S::Device));
    robot_.motors_ok = quality(S::Device) == Quality::Current && inputs_.link_connected &&
      inputs_.device_ok && !d.estop_latched;
    robot_.battery_validity.value = validity(quality(S::Battery));
    robot_.battery_ratio = quality(S::Battery) == Quality::Current ?
      battery_ : std::numeric_limits<float>::quiet_NaN();
    robot_.ready_to_walk = d.auto_eligible;
    robot_.not_ready_reason.code = d.auto_eligible ? "" : d.reason;
    robot_.not_ready_reason.message = robot_.not_ready_reason.code;
    state_->publish(robot_);
#ifdef HN_BUILD_M5
    Assessment assessment;
    assessment.version = Assessment::VERSION;
    assessment.sim_time_ns = time_ns;
    assessment.assessed_steady_ms = now / ms;
    assessment.auto_eligible = d.auto_eligible;
    assessment.teleop_eligible = d.teleop_eligible;
    assessment.stop_confirmed = d.stop_confirmed;
    assessment.held = d.held;
    assessment.estop_latched = d.estop_latched;
    assessment.reason = d.reason;
    assessment_->publish(assessment);
    if (recovery_fd_ >= 0) review_.published(d, now);
#endif

    Diagnostics report;
    report.header = robot_.header;
    auto & status = report.status.emplace_back();
    status.hardware_id = "SIM";
    status.name = "hn_motion_guard/M1";
    status.level = d.auto_eligible ? Status::OK : (d.resume_eligible ? Status::WARN : Status::ERROR);
    status.message = d.reason;
    auto add = [&](const std::string & key, const std::string & value) {
      auto & field = status.values.emplace_back();
      field.key = key;
      field.value = value;
    };
    add("reason", d.reason);
    add("assessed_steady_ms", std::to_string(now / ms));
    add("auto_eligible", boolean(d.auto_eligible));
    add("teleop_eligible", boolean(d.teleop_eligible));
    add("stop_confirmed", boolean(d.stop_confirmed));
    add("resume_eligible", boolean(d.resume_eligible));
    add("held", boolean(d.held));
    add("hold_cause", hold_cause_);
    add("body_speed_mps", std::to_string(std::hypot(robot_.twist.linear.x, robot_.twist.linear.y)));
    add("body_yaw_rate_rad_s", std::to_string(robot_.twist.angular.z));
    add("estop_input", quality(S::Device) == Quality::Current ? boolean(inputs_.estop) : "unknown");
    add("estop_latched", boolean(d.estop_latched));
    add("mcu_link", std::to_string(mcu_link_));
    add("localization_status", std::to_string(robot_.localization_status));
    add("output_enabled", "false");
    add("locomotion_code", std::to_string(locomotion_code_));
    add("locomotion_severity", std::to_string(severity_));
    for (size_t i = 0; i < count; ++i) {
      const auto s = static_cast<S>(i);
      const auto & sample = inputs_.at(s);
      const std::string key = name(s);
      add(key, label(quality(s)));
      add(key + "_stamp_ns", std::to_string(sample.stamp));
      add(key + "_age_ms", sample.received < 0 ? "-1" : std::to_string((now - sample.received) / ms));
    }
    diagnostics_->publish(report);
  }

  Inputs inputs_;
  Decision decision_;
  Robot robot_;
  float battery_ = 0.0f;
  int locomotion_code_ = -1, severity_ = -1, mcu_link_ = -1;
  std::map<Time, int> scans_;
  std::map<Time, PosePair> poses_;
  std::string hold_cause_;
  bool have_map_{}, have_mount_{};
  tf2::Transform map_odom_, odom_body_, trunk_lidar_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
#ifdef HN_BUILD_M5
  int recovery_fd_ = -1;
  LocalizationReview review_;
  using Assessment = hn_sim_interfaces::msg::GuardAssessment;
  rclcpp::Publisher<Assessment>::SharedPtr assessment_;
#endif
  rclcpp::Publisher<Robot>::SharedPtr state_;
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace hn_motion_guard

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hn_motion_guard::Monitor>());
  rclcpp::shutdown();
  return 0;
}
