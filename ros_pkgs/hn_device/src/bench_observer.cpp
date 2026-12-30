// SPDX-License-Identifier: Apache-2.0
#include "hn_device/bench.hpp"
#include "hn_device/sim.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <stdexcept>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <hn_sim_interfaces/msg/bench_frame.hpp>

namespace hn_device {
namespace {
using namespace std::chrono_literals;
using Input = hn_sim_interfaces::msg::BenchFrame;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
constexpr char rx_topic[] = "/sim/m4/rx";
constexpr char diagnostic_topic[] = "/sim/m4/diagnostics";

// Every value is an internal label, a number or a hex string. Never copy
// arbitrary text from ROS parameters or an untrusted message into a CSV row.
std::string row(const Bench::Fields & fields, bool header) {
  std::string out;
  bool first = true;
  for (const auto & [name, value] : fields) {
    if (!first) out += ',';
    first = false;
    out += header ? name : value;
  }
  return out + '\n';
}

class Observer final : public rclcpp::Node {
public:
  Observer() : Node("bench_observer", rclcpp::NodeOptions().start_parameter_services(false)
                    .start_parameter_event_publisher(false).enable_rosout(false)),
    bench_(run_id(*this), declare_parameter<std::string>("board", ""),
           declare_parameter<std::string>("leg", ""), declare_parameter<std::string>("source", "")) {
    if (get_node_topics_interface()->resolve_topic_name(rx_topic) != rx_topic ||
        get_node_topics_interface()->resolve_topic_name(diagnostic_topic) != diagnostic_topic ||
        get_parameter("use_sim_time").as_bool())
      throw std::invalid_argument("BENCH requires unremapped SIM topics and the host steady clock");
    const auto path = declare_parameter<std::string>("record_path", "");
    record_.reset(std::fopen(path.c_str(), "wx"));
    if (!record_) throw std::runtime_error("record_path must be a writable new file");
    diagnostic_ = create_publisher<Diagnostics>(diagnostic_topic, 64);
    input_ = create_subscription<Input>(rx_topic, 64,
      [this](const Input & message, const rclcpp::MessageInfo & info) {
        const auto now = now_ms();
        const auto frame = unpack(message.frame);
        const char * event = "REJECT";
        check_writer();
        if (!writer_ || !std::equal(writer_->begin(), writer_->end(),
                                   info.get_rmw_message_info().publisher_gid.data) ||
            !bench_.matches(message.firmware, message.leg, message.source)) {
          bench_.reject_envelope();
        } else if (bench_.ingest(frame, message.captured_ms, now)) {
          event = frame.data[1] == HN_STATUS ? "STATUS" : frame.data[1] == HN_FB ? "FB" : "IMU";
        }
        report(now, event, &message);
      });
    report(now_ms(), "START");
    timer_ = create_wall_timer(20ms, [this] { report(now_ms(), "TICK"); });
  }

private:
  void check_writer() {
    const auto writers = get_publishers_info_by_topic(rx_topic);
    if (writers.size() != 1 || writers.front().node_name() != "bench_mcu" ||
        writers.front().node_namespace() != "/") {
      bench_.disconnect();
      writer_.reset();
      return;
    }
    const auto & current = writers.front().endpoint_gid();
    if (writer_ && *writer_ != current) bench_.disconnect();
    writer_ = current;
  }

  void report(std::uint64_t now, const std::string & event, const Input * input = nullptr) {
    if (!input) check_writer();
    auto fields = bench_.snapshot(now);
    fields["event"] = event;
    fields["writer_ready"] = writer_ ? "true" : "false";
    fields["input.captured_ms"] = input ? std::to_string(input->captured_ms) : "";
    fields["input.id"] = input ? std::to_string(input->frame.id) : "";
    fields["input.len"] = input ? std::to_string(input->frame.len) : "";
    auto & bytes = fields["input.hex"];
    if (input) {
      constexpr char hex[] = "0123456789abcdef";
      for (const auto byte : input->frame.data) {
        bytes += hex[byte >> 4];
        bytes += hex[byte & 15];
      }
    }
    if ((event == "START" && std::fputs(row(fields, true).c_str(), record_.get()) < 0) ||
        std::fputs(row(fields, false).c_str(), record_.get()) < 0 || std::fflush(record_.get()) != 0)
      throw std::runtime_error("cannot persist BENCH observation");

    Diagnostics out;
    out.header.stamp = this->now();
    auto & status = out.status.emplace_back();
    status.name = "BENCH/SIM";
    status.hardware_id = fields.at("board") + "/" + fields.at("leg");
    status.message = fields.at("link");
    if (fields.at("estop_latched") == "true" || fields.at("faults_latched") != "0" ||
        fields.at("unexpected_activity") == "true" || fields.at("hip.fault_latched") != "0" ||
        fields.at("thigh.fault_latched") != "0" || fields.at("calf.fault_latched") != "0")
      status.level = Status::ERROR;
    else if (status.message == "LOST") status.level = Status::STALE;
    else if (event == "REJECT" || fields.at("writer_ready") != "true" ||
             fields.at("stop") == "UNKNOWN" || fields.at("estop").empty() ||
             fields.at("contactor").empty() || fields.at("bus_volts").empty())
      status.level = Status::WARN;
    else status.level = Status::OK;
    for (const auto & [key, value] : fields) {
      auto & item = status.values.emplace_back();
      item.key = key;
      item.value = value;
    }
    diagnostic_->publish(out);
  }

  Bench bench_;
  std::optional<std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>> writer_;
  std::unique_ptr<std::FILE, int (*)(std::FILE *)> record_{nullptr, std::fclose};
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostic_;
  rclcpp::Subscription<Input>::SharedPtr input_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace
}  // namespace hn_device

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<hn_device::Observer>());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "BENCH: %s\n", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
