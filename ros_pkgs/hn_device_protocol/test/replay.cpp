// SPDX-License-Identifier: Apache-2.0
// Offline IF-12 replay of policy targets and pre-command MuJoCo measurements.
#include "hn_device_protocol/telemetry.hpp"

#include <hn_receiver.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace {
using namespace hn_device_protocol;

void check(bool ok, const char * reason) {
  if (!ok) throw std::runtime_error(reason);
}

int16_t milli(float value) {
  check(std::isfinite(value) && value >= -32.768f && value <= 32.767f, "feedback overflow");
  return static_cast<int16_t>(std::lround(value * 1000.));
}

void replay(const char * path, uint8_t board) {
  const auto manifest = profile(board);
  const hn_identity id{board, manifest.config, 123, 456, 1};
  hn_receiver rx{};
  check(hn_bind(&rx, id, 1000), "bind");
  Telemetry host(manifest, id);
  std::ifstream trace(path);
  check(trace.is_open(), "missing trace");
  std::string line;
  uint32_t steps = 0;
  double target_error = 0, angle_error = 0, velocity_error = 0;
  while (std::getline(trace, line)) {
    std::istringstream row(line);
    uint32_t step;
    check(bool(row >> step) && step == steps, "step discontinuity");
    Command command;
    command.mode = Command::MODE_ACTIVE;
    auto & t = command.targets;
    std::array<float, HN_AXES> q{}, dq{};
    for (int i = 0; i < HN_AXES; ++i) {
      std::string name;
      float qt, vt, effort, kp, kd;
      check(bool(row >> name >> qt >> vt >> effort >> kp >> kd >> q[i] >> dq[i]), "bad axis");
      t.name.push_back(name);
      t.position.push_back(qt);
      t.velocity.push_back(vt);
      t.effort.push_back(effort);
      t.kp.push_back(kp);
      t.kd.push_back(kd);
    }
    check((row >> std::ws).eof(), "extra trace data");

    const uint32_t mcu_ms = 1000 + step * 20;
    const uint64_t host_ms = 900000 + step * 20;
    const uint32_t seq = step + 1;
    auto report = [&](const hn_message & msg) {
      hn_frame f{};
      check(hn_encode(&msg, &f) && host.ingest(f, host_ms), "telemetry rejected");
    };
    hn_message status{};
    status.kind = HN_STATUS;
    status.identity = id;
    status.seq = seq;
    status.body.status.mcu_ms = mcu_ms;
    status.body.status.accepted = rx.accepted;
    status.body.status.applied = rx.applied;
    status.body.status.rejection = rx.rejection;
    report(status);
    check(host.status().accepted == step && host.status().applied == step &&
          host.status().rejection == HN_OK, "wrong previous acknowledgement");
    const auto beacon = host.beacon();
    check(beacon.has_value(), "no clock anchor");
    Batch batch;
    const Timing timing{host_ms, 40, host_ms + 1, *beacon};
    check(encode_command(manifest, id, seq, command, timing, batch) == Error::Ok &&
          batch.count == HN_LEGS, "command rejected");
    for (const auto & frame : batch.frames) {
      check(hn_receive(&rx, &frame, mcu_ms + 2) == HN_OK, "assembly failed");
      check(rx.applied == step, "partial application");
    }
    check(rx.accepted == seq && hn_apply(&rx, mcu_ms + 3) && rx.applied == seq, "apply failed");

    // Transform policy order to leg order independently from the host's name lookup.
    for (uint8_t leg = 0; leg < HN_LEGS; ++leg) {
      hn_message fb{};
      fb.kind = HN_FB;
      fb.identity = id;
      fb.seq = seq;
      fb.part = leg;
      fb.body.fb.mcu_ms = mcu_ms;
      fb.body.fb.valid = 7;
      for (int joint = 0; joint < 3; ++joint) {
        const auto source = joint * HN_LEGS + leg;
        const auto slot = leg * 3 + joint;
        check(t.name[source] == manifest.axes[slot].name, "policy name mismatch");
        const auto & a = rx.output[slot];
        target_error = std::max(target_error, std::abs(t.position[source] - a.q_mrad / 1000.));
        check(a.dq_mrad_s == 0 && a.tau_mNm == 0 &&
              std::abs(t.kp[source] - a.kp_centi / 100.) <= 0.005 &&
              std::abs(t.kd[source] - a.kd_milli / 1000.) <= 0.0005, "PD mismatch");
        fb.body.fb.axes[joint] = {milli(q[source]), milli(dq[source]), 0, 0, 0};
      }
      report(fb);
    }
    check(host.complete(host_ms, 40), "incomplete 12-axis observation");
    for (int i = 0; i < HN_AXES; ++i) {
      const auto & sample = host.legs()[i % HN_LEGS].joints[i / HN_LEGS];
      angle_error = std::max(angle_error, std::abs(sample.position - q[i]));
      velocity_error = std::max(velocity_error, std::abs(sample.velocity - dq[i]));
    }
    ++steps;
  }
  check(steps == 200, "wrong trace length");
  check(std::max({target_error, angle_error, velocity_error}) <= 0.000500001, "quantization error");
  check(hn_tick(&rx, rx.active_until) == HN_DEADLINE && !rx.active, "stale output");
  std::cout << (board == HN_PCBA ? "PCBA" : "R7") << " " << steps << " steps, "
            << steps * HN_AXES << " axes, " << steps * (HN_LEGS * 2 + 1) << " frames"
            << ", max |error| target=" << target_error << " rad, q=" << angle_error
            << " rad, dq=" << velocity_error << " rad/s, expiry blocked\n";
}
}  // namespace

int main(int argc, char ** argv) {
  try {
    check(argc == 2, "usage: replay TRACE");
    replay(argv[1], HN_PCBA);
    replay(argv[1], HN_R7);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
