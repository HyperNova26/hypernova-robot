// SPDX-License-Identifier: Apache-2.0
#include "hn_device/grants.hpp"

#include <hn_device_protocol/telemetry.hpp>
#include <hn_interfaces/msg/device_fault.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/battery_state.hpp>

namespace hn_device {
namespace {
using namespace std::chrono_literals;
namespace protocol = hn_device_protocol;
using Fault = hn_interfaces::msg::DeviceFault;
using Battery = sensor_msgs::msg::BatteryState;
using Clock = rosgraph_msgs::msg::Clock;
using Info = rclcpp::MessageInfo;

class Device final : public rclcpp::Node {
public:
  Device() : Node("hn_device"), run_(run_id(*this)), id_(identity(run_, 1)),
             profile_(protocol::profile(id_.board)), telemetry_(profile_, id_) {
    const auto sticky = rclcpp::QoS(1).reliable().transient_local();
    fault_ = create_publisher<Fault>("/sim/m3/device_fault", sticky);
    battery_ = create_publisher<Battery>("/sim/m3/device_battery", sticky);
    report_ = create_publisher<Report>("/sim/m3/device", 1);
    tx_ = create_publisher<Frame>("/sim/m3/tx", 64);
    clock_ = create_subscription<Clock>("/clock", rclcpp::ClockQoS(),
      [this](const Clock & m) { sim_time_ = m.clock; });
    rx_ = create_subscription<Frame>("/sim/m3/rx", 64,
      [this](const Frame & f, const Info & info) {
        if (!sole_writer(*this, "/sim/m3/rx", "virtual_mcu", info)) return;
        const auto now = now_ms();
        // A late observation between watchdog ticks must not hide a gap.
        check_ack(now);
        if (moving_ && !feedback_ok(now)) revoke("FEEDBACK_LOST");
        telemetry_.ingest(unpack(f), now);
        // A partly received new group may use the previous complete sample.
        // An explicit invalid bit supersedes it immediately, even without a fault code.
        const auto invalid = telemetry_.invalid_axis();
        if (invalid) complete_ = {};
        else if (telemetry_.complete(now, 60)) complete_ = telemetry_.legs()[0].stamp;
        const auto & s = telemetry_.status();
        if (telemetry_.hazards().any()) revoke("DEVICE_FAULT");
        else if (invalid) revoke("INVALID_FEEDBACK:" + profile_.axes[*invalid].name);
        else if (moving_ && last_sample_ && s.stamp.seq > first_status_ && s.rejection)
          revoke("MCU_REJECTED");
        else if (moving_ && s.applied > last_sample_) revoke("ACK_CONFLICT");
        else if (moving_ && s.applied > last_ack_) {
          last_ack_ = s.applied;
          ack_until_ = now + 65;
        }
        else if (moving_ && !feedback_ok(now)) revoke("FEEDBACK_LOST");
      });
    bind_ = create_subscription<Request>("/sim/m3/bind", 10,
      [this](const Request & r, const Info & info) {
        const auto now = now_ms();
        if (!sole_writer(*this, "/sim/m3/bind", "m3_supervisor", info) ||
            (r.kind != Request::ACQUIRE_AUTO && r.kind != Request::ACQUIRE_TELEOP) ||
            r.run_id != run_ || !r.seq || !r.issued_ms || r.issued_ms > now || now - r.issued_ms > 200 ||
            r.generation <= id_.generation || moving_) return;
        id_ = identity(run_, r.generation);
        grants_.clear();
        telemetry_ = protocol::Telemetry(profile_, id_);
        complete_ = {};
        last_status_ = 0;
        hazard_sent_ = estop_sent_ = false;
        revoked_ = false;
        last_sample_ = 0;
        last_ack_ = ack_until_ = 0;
        reason_ = "BOUND";
      });
    motion_ = create_subscription<Motion>("/sim/m3/cmd_vel", 1,
      [this](const Motion & m, const Info & info) {
        // An idle generation-zero announcement may precede DDS discovery.
        // It cannot grant or withdraw this receiver's active generation.
        if (m.run_id != run_ || m.generation != id_.generation || revoked_) return;
        if (!sole_writer(*this, "/sim/m3/cmd_vel", "motion_authority", info))
          return revoke("WRITER");
        if (!m.active) {
          if (moving_ || m.mode == Motion::NONE) revoke("WITHDRAWN");
          return;
        }
        const auto now = now_ms();
        if (!feedback_ok(now)) return revoke("FEEDBACK_LOST");
        if (!grants_.observe(m, run_, now)) return revoke("INVALID_GRANT");
        moving_ = true;
      });
    commands_ = create_subscription<JointSample>("/sim/m3/joint_cmd", 1,
      [this](const JointSample & sample, const Info & info) {
        if (!sole_writer(*this, "/sim/m3/joint_cmd", "motion_authority", info))
          return revoke("WRITER");
        command(sample);
      });
    watchdog_ = create_wall_timer(5ms, [this] { tick(); });
  }

private:
  void check_ack(uint64_t now) {
    if (moving_ && last_ack_ < last_sample_ && now >= ack_until_) revoke("ACK_TIMEOUT");
  }

  bool feedback_ok(uint64_t now) const {
    const auto & s = telemetry_.status();
    return !telemetry_.hazards().any() && telemetry_.fresh(complete_, now, 60) &&
      telemetry_.fresh(s.stamp, now, 50) && s.estop == false && s.contactor == true &&
      s.charging == false && s.docked == false && s.bus_volts && *s.bus_volts > 0 &&
      s.battery_fraction.has_value();
  }

  void revoke(const std::string & why) {
    if (revoked_) return;
    grants_.clear();
    moving_ = false;
    revoked_ = true;
    reason_ = why;
    protocol::Command stop;
    stop.mode = stop.MODE_CUT;
    protocol::Batch batch;
    if (protocol::encode_command(profile_, id_, 1, stop, {}, batch) == protocol::Error::Ok)
      tx_->publish(pack(batch.frames[0]));
  }

  void command(const JointSample & sample) {
    const auto now = now_ms();
    check_ack(now);
    if (revoked_) return;
    if (count_publishers("/sim/m3/tx") != 1) return revoke("TX_WRITER");
    const auto & grant = sample.grant;
    if (!moving_ || grant.generation != id_.generation ||
        !grants_.consume(sample, now) || !valid_targets(sample)) {
      ++rejected_;
      return revoke("UNAUTHORIZED_JOINT");
    }
    const auto beacon = telemetry_.beacon();
    if (!feedback_ok(now) || !beacon) return revoke("FEEDBACK_LOST");
    // Use the original policy time. Neither queueing nor approval refreshes the deadline.
    const auto ttl = static_cast<uint32_t>(grant.expires_ms - sample.sampled_ms);
    protocol::Timing timing{sample.sampled_ms, ttl, now, *beacon};
    protocol::Batch batch;
    if (protocol::encode_command(profile_, id_, grant.seq, sample.command, timing, batch)
        != protocol::Error::Ok) {
      ++rejected_;
      return revoke("ENCODE_REJECTED");
    }
    // Rejections seen while idle (e.g. an old session replay) are not a
    // response to this generation's first command. Wait for a new STATUS.
    if (!last_sample_) first_status_ = telemetry_.status().stamp.seq;
    if (last_ack_ == last_sample_) ack_until_ = now + 65;
    for (const auto & f : batch.frames) tx_->publish(pack(f));
    last_sample_ = grant.seq;
    reason_ = "SENT";
  }

  void tick() {
    const auto now = now_ms();
    const auto & status = telemetry_.status();
    const auto & hazard = telemetry_.hazards();
    const bool healthy = feedback_ok(now);
    check_ack(now);
    if (moving_) {
      if (!grants_.live(now)) revoke("EXPIRED");
      else if (!healthy) revoke("FEEDBACK_LOST");
      else if (count_publishers("/sim/m3/tx") != 1) revoke("TX_WRITER");
      else if (count_publishers("/sim/m3/joint_cmd") > 1 ||
               count_publishers("/sim/m3/cmd_vel") > 1) revoke("WRITER");
    }
    if (++ticks_ % 2) return;
    Report r;
    r.run_id = run_;
    r.generation = id_.generation;
    r.seq = last_sample_;
    r.accepted = status.accepted;
    r.applied = status.applied;
    r.rejected = rejected_;
    r.ready = healthy && !revoked_;
    r.active = moving_ && last_ack_;
    r.stamp_ms = now;
    r.reason = reason_;
    report_->publish(r);

    // A rising fault may be reported at a frozen SIM stamp. Never use that
    // event as an excuse to refresh an old battery or device measurement.
    if (!sim_time_.sec && !sim_time_.nanosec) return;
    const bool fresh = last_stamp_ != sim_time_ && status.stamp.seq &&
      last_status_ != status.stamp.seq && telemetry_.fresh(status.stamp, now, 50);
    const bool rising = (hazard.any() && !hazard_sent_) || (hazard.estop && !estop_sent_);
    if (!fresh && !rising) return;
    hazard_sent_ = hazard.any();
    estop_sent_ = hazard.estop;
    Fault f;
    f.header.stamp = fresh ? sim_time_ : last_stamp_;
    f.header.frame_id = "trunk";
    f.mcu_link = telemetry_.fresh(status.stamp, now, 50) ? Fault::LINK_CONNECTED : Fault::LINK_DISCONNECTED;
    f.estop_pressed = hazard.estop;
    f.emergency = hazard.any() || !healthy;
    for (unsigned i = 0; i < HN_AXES; ++i) {
      f.joint_names.push_back(profile_.axes[i].name);
      f.motor_fault_codes.push_back(hazard.joint_faults[i]);
    }
    fault_->publish(f);
    if (!fresh) return;
    last_stamp_ = sim_time_;
    last_status_ = status.stamp.seq;
    Battery b;
    b.header = f.header;
    b.present = status.battery_fraction.has_value();
    b.percentage = status.battery_fraction.value_or(0);
    battery_->publish(b);
  }

  const uint32_t run_;
  hn_identity id_;
  const protocol::Profile profile_;
  protocol::Telemetry telemetry_;
  protocol::Sample complete_{};
  Grants grants_;
  bool revoked_{}, moving_{}, hazard_sent_{}, estop_sent_{};
  uint64_t ack_until_{};
  uint32_t last_ack_{};
  uint32_t last_sample_{}, rejected_{}, ticks_{}, last_status_{}, first_status_{};
  std::string reason_{"BOUND"};
  builtin_interfaces::msg::Time sim_time_, last_stamp_;
  rclcpp::Publisher<Fault>::SharedPtr fault_;
  rclcpp::Publisher<Battery>::SharedPtr battery_;
  rclcpp::Publisher<Report>::SharedPtr report_;
  rclcpp::Publisher<Frame>::SharedPtr tx_;
  rclcpp::Subscription<Clock>::SharedPtr clock_;
  rclcpp::Subscription<Frame>::SharedPtr rx_;
  rclcpp::Subscription<Request>::SharedPtr bind_;
  rclcpp::Subscription<Motion>::SharedPtr motion_;
  rclcpp::Subscription<JointSample>::SharedPtr commands_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};
}  // namespace
}  // namespace hn_device

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hn_device::Device>());
  rclcpp::shutdown();
  return 0;
}
