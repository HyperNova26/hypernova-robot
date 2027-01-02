// SPDX-License-Identifier: Apache-2.0
// Offline IF-12 exercise. No ROS runtime, transport, hardware or real calibration.
#include <hn_mapping.h>
#include <hn_receiver.h>
#include <hn_device_protocol/telemetry.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace {
using namespace hn_device_protocol;
using Targets = hn_interfaces::msg::JointTargets;
static_assert(Command::MODE_CUT == 2 && Command::MODE_ACTIVE == 3);
static_assert(std::is_same_v<decltype(Command::mode), uint8_t>);
static_assert(std::is_same_v<decltype(Targets::name), std::vector<std::string>>);
static_assert(std::is_same_v<decltype(Targets::position), std::vector<float>> &&
              std::is_same_v<decltype(Targets::velocity), std::vector<float>> &&
              std::is_same_v<decltype(Targets::kp), std::vector<float>> &&
              std::is_same_v<decltype(Targets::kd), std::vector<float>> &&
              std::is_same_v<decltype(Targets::effort), std::vector<float>>);
constexpr uint32_t mcu = 1000, host = 90000, applied_at = 3, cut_at = 23;
constexpr double still = .020;  // Synthetic fixture only, rad/s.

void check(bool value, const char * what) {
  if (!value) throw std::runtime_error(what);
}

int neutral(int slot) {
  if (slot % 3 == 0) return (slot / 3) % 2 ? -100 : 100;
  if (slot % 3 == 1) return slot < 6 ? 800 : 1000;
  return -1500;
}

struct Trial {
  Profile p;
  hn_identity id;
  hn_receiver rx{};
  Telemetry telemetry;
  int first, count, sign;
  std::string fault;
  std::array<hn_target, HN_AXES> applied{};
  int frames{}, stop_ms{-1}, expiry_ms{-1};

  Trial(uint8_t board, int begin, int width, int direction, std::string injection)
  : p(profile(board)), id{board, p.config, 81, 91, 1}, telemetry(p, id),
    first(begin), count(width), sign(direction), fault(std::move(injection)) {}

  bool selected(int i) const { return i >= first && i < first + count; }

  void report(const hn_message & msg, uint32_t time) {
    hn_frame frame{};
    check(hn_encode(&msg, &frame) && telemetry.ingest(frame, host + time), "IF-12 telemetry");
    ++frames;
  }

  void status(uint32_t seq, uint32_t time) {
    hn_message msg{};
    msg.kind = HN_STATUS;
    msg.identity = id;
    msg.seq = seq;
    auto & s = msg.body.status;
    s.mcu_ms = mcu + time;
    s.accepted = rx.accepted;
    s.applied = rx.applied;
    report(msg, time);
    check(telemetry.status().accepted == rx.accepted && telemetry.status().applied == rx.applied,
          "wrong command acknowledgement");
  }

  Command request() const {
    Command cmd{};
    cmd.mode = Command::MODE_ACTIVE;
    auto & t = cmd.targets;
    // Policy order differs from IF-12 order. All 12 slots are mandatory;
    // unselected slots have zero gains, velocity and feed-forward torque.
    for (int n = 0; n < HN_AXES; ++n) {
      const int i = (n % 4) * 3 + n / 4;
      const bool on = selected(i);
      const int d = on ? sign : 0;
      t.name.push_back(p.axes[i].name);
      t.position.push_back((neutral(i) + d * (4 + i)) / 1000.f);
      t.velocity.push_back(d * (50 + 2 * i) / 1000.f);
      t.effort.push_back(d * .025f);
      t.kp.push_back(on ? 1.5f : 0.f);
      t.kd.push_back(on ? .05f : 0.f);
      if (i == first && fault == "limit") t.velocity.back() = .101f;
      if (!on && fault == "outside_mask") t.kp.back() = .1f;
    }
    if (fault == "duplicate_name") t.name[0] = t.name[1];
    return cmd;
  }

  std::string preflight() const {
    for (int i = 0; i < HN_AXES; ++i) {
      const auto & a = p.axes[i];
      const auto * b = hn_lookup_axis(id.board, id.config, i);
      if (!b || a.bus != b->bus || a.motor_id != b->motor_id || a.direction != b->direction ||
          a.zero_mrad != b->zero_mrad || a.gear_centi != b->gear_centi) return "MAPPING";
      const auto & q = rx.queued[i];
      if (!selected(i)) {
        if (q.q_mrad != neutral(i) || q.dq_mrad_s || q.tau_mNm || q.kp_centi || q.kd_milli)
          return "UNSELECTED_AXIS";
      } else {
        // A small test envelope around the nominal posture, not a hardware limit.
        if (std::abs(q.q_mrad - neutral(i)) > 20 || std::abs(q.dq_mrad_s) > 100 ||
            std::abs(q.tau_mNm) > 50 || q.kp_centi > 200 || q.kd_milli > 100) return "LIMIT";
        check(q.q_mrad == neutral(i) + sign * (4 + i) && q.dq_mrad_s == sign * (50 + 2 * i) &&
              q.tau_mNm == sign * 25 && q.kp_centi == 150 && q.kd_milli == 50, "wrong slot");
      }
    }
    return "";
  }

  // Ideal encoder fixture. The C table produces rotor observations; the independent
  // host manifest converts them back to joint units before encoding the FB message.
  hn_feedback_axis encoder(int i, int step) const {
    const auto & a = p.axes[i];
    const auto & b = *hn_lookup_axis(id.board, id.config, i);
    const double ratio = b.direction * b.gear_centi / 100.;
    const double host_ratio = a.direction * a.gear_centi / 100.;
    const double initial = applied[i].dq_mrad_s;
    // Move for 20 ms, then coast linearly to rest over 40 ms after STOP.
    const double t = std::min(step * .020, .040);
    const bool coast = i == first && fault == "coast";
    const double q = neutral(i) + initial * (.020 + (coast ? step * .020 : t - t * t / .080));
    const double dq = coast ? initial : initial * (1 - t / .040);
    const double rotor_q = b.zero_mrad + ratio * q;
    const double rotor_dq = ratio * dq * ((i == first && fault == "reverse") ? -1 : 1);
    hn_feedback_axis sample{};
    sample.q_mrad = std::lround((rotor_q - a.zero_mrad) / host_ratio);
    sample.dq_mrad_s = std::lround(rotor_dq / host_ratio);
    sample.temp_deci_c = 245;
    if (i == first && fault == "position") sample.q_mrad += 10;
    if (i == first && fault == "speed") sample.dq_mrad_s += 12;
    if (i == first && fault == "axis_fault") sample.fault = 32;
    return sample;
  }

  std::string observe(int step, bool & stopped) {
    const uint32_t time = cut_at + 20 * step, seq = 1 + step;
    for (int part = first / 3; part <= (first + count - 1) / 3; ++part) {
      hn_message msg{};
      msg.kind = HN_FB;
      msg.identity = id;
      msg.seq = seq;
      msg.part = part;
      msg.body.fb.mcu_ms = mcu + time;
      if (fault == "mixed" && part == 3) --msg.body.fb.mcu_ms;
      for (int j = 0; j < 3; ++j) {
        const int i = 3 * part + j;
        if (!selected(i) || (i == first && (fault == "missing" || (step && fault == "stop_missing"))))
          continue;
        msg.body.fb.valid |= 1u << j;
        msg.body.fb.axes[j] = encoder(i, step);
      }
      report(msg, time);
    }
    double peak = 0.;
    for (int i = first; i < first + count; ++i) {
      const auto & leg = telemetry.legs()[i / 3];
      const auto & j = leg.joints[i % 3];
      if (leg.stamp.seq != seq || leg.stamp.mcu_ms != mcu + time) return "MIXED_SAMPLE";
      if (!telemetry.fresh(leg.stamp, host + time, 40) || !j.valid) return "MISSING_FEEDBACK";
      const auto & a = p.axes[i];
      if (!step) {
        std::cout << "AXIS " << a.name << ' ' << a.bus << ' ' << int(a.motor_id) << ' '
                  << int(a.direction) << ' ' << a.zero_mrad << ' ' << a.gear_centi << ' '
                  << applied[i].q_mrad / 1000. << ' ' << applied[i].dq_mrad_s / 1000. << ' '
                  << j.position << ' ' << j.velocity << ' ' << j.fault << '\n';
      }
      if (j.fault || telemetry.hazards().joint_faults[i]) return "AXIS_FAULT";
      if (!step) {
        const double v = sign * (50 + 2 * i) / 1000.;
        if (j.velocity * v <= 0) return "REVERSE";
        if (std::abs(j.velocity - v) > .000500001) return "SPEED";
        if (std::abs(j.position - (neutral(i) / 1000. + .020 * v)) > .000500001)
          return "POSITION";
      }
      peak = std::max(peak, std::abs(j.velocity));
    }
    if (telemetry.hazards().any()) return "HAZARD";
    check(telemetry.complete(host + time, 40) == (count == HN_AXES), "12-axis completeness");
    stopped = peak < still;
    if (step) std::cout << "SPEED " << 20 * step << ' ' << peak << '\n';
    return "";
  }

  std::string run() {
    check(hn_bind(&rx, id, mcu), "initial binding");
    status(1, 0);
    const Timing timing{host, 40, host + 1, telemetry.beacon().value()};
    if (fault == "wrong_bus") p.axes[first].bus = "INVALID";
    if (fault == "wrong_sign") p.axes[first].direction *= -1;
    if (fault == "wrong_zero") ++p.axes[first].zero_mrad;
    if (fault == "wrong_ratio") ++p.axes[first].gear_centi;
    if (fault == "wrong_board") p.config = id.board == HN_R7 ? HN_CONFIG_PCBA : HN_CONFIG_R7;
    Batch batch;
    const auto error = encode_command(p, id, 1, request(), timing, batch);
    if (error != Error::Ok) {
      check(batch.count == 0 && !rx.ready, "partial batch on failure");
      return error == Error::Profile ? "MAPPING" : error == Error::Name ? "NAME" : "ENCODE";
    }
    check(batch.count == HN_LEGS, "incomplete command");
    if (fault == "old_generation") {
      auto next = id;
      ++next.generation;
      check(hn_bind(&rx, next, mcu + 1), "new generation");
    }
    for (const auto & f : batch.frames) {
      ++frames;
      const auto result = hn_receive(&rx, &f, mcu + 2);
      if (result == HN_SESSION) return "SESSION";
      check(result == HN_OK && !rx.active && !rx.applied, "assembly");
    }
    check(rx.ready && rx.accepted == 1, "missing acknowledgement");
    const auto blocked = preflight();
    if (!blocked.empty()) {
      hn_block(&rx);
      return blocked;
    }
    check(hn_apply(&rx, mcu + applied_at) && rx.active && rx.applied == 1, "application");
    std::copy_n(rx.output, HN_AXES, applied.begin());
    status(2, applied_at);
    bool stopped = false;
    const auto result = observe(0, stopped);
    if (fault == "disconnect") {
      const auto until = rx.active_until;
      check(hn_tick(&rx, until - 1) == HN_OK && rx.active, "early timeout");
      if (hn_tick(&rx, until) != HN_DEADLINE || rx.active) return "EXPIRY_FAILED";
      expiry_ms = until - mcu - applied_at;
      check(!telemetry.fresh(telemetry.legs()[first / 3].stamp, host + cut_at + 40, 40),
            "disconnection refreshed feedback");
      return "DEADLINE";
    }
    Command cut{};
    cut.mode = Command::MODE_CUT;
    check(encode_command(p, id, 2, cut, timing, batch) == Error::Ok && batch.count == 1, "STOP encode");
    ++frames;
    check(hn_receive(&rx, &batch.frames[0], mcu + cut_at) == HN_OK && !rx.active &&
          !rx.ready && !hn_apply(&rx, mcu + cut_at), "STOP did not close output");
    if (!result.empty()) return result;
    check(!stopped, "no observed motion");
    int consecutive = 0;
    for (int step = 1; step <= 3; ++step) {
      const auto bad = observe(step, stopped);
      if (!bad.empty()) return bad;
      // STOP acknowledgment alone is never evidence of physical rest.
      consecutive = stopped ? consecutive + 1 : 0;
      if (consecutive == 2) {
        stop_ms = step * 20;
        return "STOPPED";
      }
    }
    return "STILL_MOVING";
  }
};
}  // namespace

int main(int argc, char ** argv) {
  try {
    check(argc == 6, "expected board, first axis, width, sign, injection");
    const std::string board(argv[1]);
    const int first = std::stoi(argv[2]), width = std::stoi(argv[3]), sign = std::stoi(argv[4]);
    check((board == "PCBA" || board == "R7") && (width == 1 || width == 3 || width == 12) &&
          first >= 0 && first <= HN_AXES - width && first % width == 0 && std::abs(sign) == 1, "bad trial");
    Trial t(board == "R7" ? HN_R7 : HN_PCBA, first, width, sign, argv[5]);
    const auto reason = t.run();
    std::cout << "RESULT " << reason << ' ' << t.rx.active << ' ' << t.rx.ready << ' '
              << t.rx.accepted << ' ' << t.rx.applied << ' ' << t.frames << ' '
              << t.stop_ms << ' ' << t.expiry_ms << '\n';
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
