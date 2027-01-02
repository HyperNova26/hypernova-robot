// SPDX-License-Identifier: Apache-2.0
// Offline IF-21 -> IF-12 -> GO -> IF-12 -> host. No ROS graph or serial port.
#include "hn_control.h"
#include "hn_device_protocol/telemetry.hpp"
#include "virtual_motor.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace {
using namespace hn_device_protocol;
using Motors = std::array<m22::VirtualMotor, HN_AXES>;

void check(bool ok, const char *reason) {
  if (!ok) throw std::runtime_error(reason);
}

// Both sources use joint-major policy order. IF-12 and GO use leg-major slots.
Command targets(const Profile &p, unsigned step, std::istream *trace) {
  Command cmd;
  cmd.mode = Command::MODE_ACTIVE;
  auto &t = cmd.targets;
  std::istringstream row;
  if (trace) {
    std::string line;
    unsigned index;
    check(bool(std::getline(*trace, line)), "missing policy row");
    row.str(line);
    check(bool(row >> index) && index == step, "policy step mismatch");
  }
  for (unsigned i = 0; i < HN_AXES; ++i) {
    const auto slot = (i % HN_LEGS) * 3 + i / HN_LEGS;
    const auto &axis = p.axes[slot];
    float q, dq, tau, kp, kd;
    if (trace) {
      std::string name;
      float observed_q, observed_dq;
      check(bool(row >> name >> q >> dq >> tau >> kp >> kd >> observed_q >> observed_dq)
            && name == axis.name, "unexpected policy axes");
    } else {
      const float sign = (i + step / 10) % 2 ? -1.f : 1.f;
      const float nominal[] = {axis.direction * .1f, .8f, -1.5f};
      q = nominal[axis.motor_id] + .01f * (int((step + i) % 11) - 5);
      dq = sign * (.12f + i * .1f);
      tau = -sign * (.25f + i * .2f);
      kp = 12.f + i;
      kd = .1f + .03f * i;
    }
    t.name.push_back(axis.name);
    t.position.push_back(q);
    t.velocity.push_back(dq);
    t.effort.push_back(tau);
    t.kp.push_back(kp);
    t.kd.push_back(kd);
  }
  check(!trace || (row >> std::ws).eof(), "extra policy values");
  return cmd;
}

void compare(const Profile &p, const Command &cmd, const Motors &motors, const Telemetry &host) {
  const auto &t = cmd.targets;
  for (unsigned slot = 0; slot < HN_AXES; ++slot) {
    const auto &axis = p.axes[slot];
    const auto &m = motors[slot];
    const auto &r = m.last;
    const auto &j = host.legs()[slot / 3].joints[slot % 3];
    const unsigned i = (slot % 3) * HN_LEGS + slot / 3;
    const double zero = axis.zero_mrad / 1000.;
    const double ratio = axis.direction * axis.gear_centi / 100.;
    const auto milli = [](double v) { return std::round(v * 1000.) / 1000.; };
    // One GO truncation unit plus float error. Derive from IF-21, not MCU state.
    check(r.id == axis.motor_id && r.mode == 1 &&
          std::abs(r.q - zero - milli(t.position[i]) * ratio) < .000194 &&
          std::abs(r.dq - milli(t.velocity[i]) * ratio) < .02455 &&
          std::abs(r.tau - milli(t.effort[i]) / ratio) < .003907 &&
          std::abs(r.kp - t.kp[i] / (ratio * ratio)) < .000782 &&
          std::abs(r.kd - milli(t.kd[i]) / (ratio * ratio)) < .000782,
          "wrong rotor command");
    // Allow half a GO measurement unit and half an IF-12 unit.
    check(std::abs(j.position - (m.q - zero) / ratio) < .000517 &&
          std::abs(j.velocity - m.dq / ratio) < .00245 &&
          std::abs(j.effort - m.tau * ratio) < .01287 &&
          j.temperature == 30 + axis.motor_id && j.valid && !j.fault,
          "wrong measured joint feedback");
  }
}

struct Exchange {
  hn_transmission tx[HN_AXES]{};
  uint8_t rx[HN_AXES][HN_MOTOR_RX_LEN]{};
};

Exchange sweep(hn_control &c, const Profile &p, Motors &motors, uint64_t start, bool brake) {
  Exchange frames;
  const auto dispatch = brake ? hn_control_brake : hn_control_take;
  for (unsigned id = 0; id < 3; ++id) {
    const auto now = start + id * 110;
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      const auto slot = leg * 3 + id;
      auto &m = motors[slot];
      auto &tx = frames.tx[slot];
      auto &rx = frames.rx[slot];
      check(dispatch(&c, leg, now, &tx) && tx.ticket.slot == slot &&
            tx.bus && p.axes[slot].bus == tx.bus, "wrong bus or slot");
      check(m.exchange(tx.bytes, sizeof tx.bytes, rx, sizeof rx) &&
            m.last.mode == (brake ? 0 : 1), "unexpected GO mode or frame");
    }
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
      const auto slot = leg * 3 + id;
      const auto &rx = frames.rx[slot];
      check(hn_control_reply(&c, leg, frames.tx[slot].ticket, rx, sizeof rx, now + 100),
            "GO response rejected");
    }
  }
  return frames;
}

void record(std::ostream &out, const char *board, const char *source, const hn_control &c,
            const Exchange &frames, const Telemetry &host) {
  const auto hex = [&](const auto &bytes) {
    constexpr char digits[] = "0123456789abcdef";
    out << '"';
    for (auto b : bytes) out << digits[b >> 4] << digits[b & 15];
    out << '"';
  };
  auto array = [&](const char *key, auto write) {
    out << ",\"" << key << "\":[";
    for (unsigned i = 0; i < HN_AXES; ++i) {
      if (i) out << ',';
      write(i);
    }
    out << ']';
  };
  out << "{\"board\":\"" << board << "\",\"source\":\"" << source
      << "\",\"seq\":" << c.confirmed << ",\"started_us\":" << c.motion.started_us;
  array("tx", [&](unsigned i) { hex(frames.tx[i].bytes); });
  array("rx", [&](unsigned i) { hex(frames.rx[i]); });
  array("q_mrad", [&](unsigned i) {
    out << std::lround(host.legs()[i / 3].joints[i % 3].position * 1000.);
  });
  array("target_mrad", [&](unsigned i) { out << c.rx.output[i].q_mrad; });
  out << "}\n";
}

void replay(uint8_t board, const char *path, std::ostream &out) {
  const auto name = board == HN_PCBA ? "PCBA" : "R7";
  const auto source = path ? "4999" : "synthetic";
  const auto p = profile(board);
  const hn_identity identity{board, p.config, 123, 456, 1};
  Telemetry host(p, identity);
  hn_control c{};
  Motors motors{};
  for (unsigned i = 0; i < HN_AXES; ++i) motors[i] = m22::standing_motor(i);
  std::ifstream trace;
  if (path) trace.open(path);
  const unsigned cycles = path ? 5 : 200;
  uint64_t us = 1000000;
  uint32_t report_seq = 0;
  auto report = [&](uint64_t stamp, unsigned confirmed, bool valid) {
    hn_frame frames[1 + HN_LEGS]{};
    check(hn_control_report(&c, ++report_seq, stamp, frames), "report failed");
    const auto received = 900000 + stamp / 1000;
    for (const auto &frame : frames) check(host.ingest(frame, received), "telemetry rejected");
    check(host.status().stamp.mcu_ms == stamp / 1000 &&
          host.status().applied == confirmed && host.status().accepted == confirmed &&
          host.complete(received, 40) == valid, "incorrect IF-12 status");
    const auto measured_ms = (valid ? us : stamp) / 1000;
    for (const auto &leg : host.legs()) {
      check(leg.stamp.seq == report_seq && leg.stamp.mcu_ms == measured_ms, "FB timestamp");
      for (const auto &j : leg.joints) check(j.valid == valid, "FB validity");
    }
  };
  check(hn_control_bind(&c, identity, us), "bind failed");
  report(us, 0, false);
  // Policy rounds cross a millisecond boundary. Synthetic rounds leave room
  // for CUT in the same MCU tick as the last valid feedback.
  us += path ? 2800 : 2400;
  for (unsigned n = 0; n <= cycles; ++n) {
    const bool stopping = n == cycles;
    const bool cut = stopping && !path;
    Command cmd;
    if (cut) cmd.mode = Command::MODE_CUT;
    else cmd = targets(p, n, path ? &trace : nullptr);
    const auto beacon = host.beacon();
    check(bool(beacon), "missing beacon");
    const auto host_ms = 900000 + us / 1000;
    const Timing timing{host_ms - 1, 40, host_ms, *beacon};
    Batch batch;
    check(encode_command(p, identity, n + 1, cmd, timing, batch) == Error::Ok &&
          batch.count == (cut ? 1u : unsigned(HN_LEGS)), "IF-21 encoding failed");
    for (unsigned part = 0; part < batch.count; ++part) {
      const bool rejected = path && stopping && part == HN_LEGS - 1;
      check(hn_control_receive(&c, &batch.frames[part], us) == (rejected ? HN_BLOCKED : HN_OK)
            && c.confirmed == n && !c.busy, "unexpected IF-12 assembly");
    }
    if (stopping) {
      check(!c.rx.bound && !c.rx.active && !c.rx.ready &&
            (cut ? c.stop == HN_CUT : c.rx.rejection == HN_BLOCKED), "stop failed");
      hn_transmission unused{};
      for (unsigned leg = 0; leg < HN_LEGS; ++leg)
        check(!hn_control_take(&c, leg, us, &unused), "FOC after stop");
      if (cut) {
        hn_frame frames[1 + HN_LEGS]{};
        check(hn_control_report(&c, ++report_seq, us, frames), "same-tick CUT report failed");
        const auto received = 900000 + us / 1000;
        for (const auto &frame : frames)
          check(!host.ingest(frame, received), "same-tick CUT advanced a measurement");
        check(!host.complete(received, 40), "host retained valid feedback after CUT");
        for (const auto &leg : host.legs())
          for (const auto &j : leg.joints) check(!j.valid, "same-tick CUT missed an axis");
      }
      report(us + (cut ? 1000 : 0), n, false);
      check(host.hazards().any() == !cut && host.status().rejection == (cut ? HN_OK : HN_BLOCKED),
            "host failed to distinguish CUT from an MCU rejection");
      sweep(c, p, motors, us + 1000, true);
      check(c.brake.answered == HN_ALL_AXES && c.confirmed == n, "brake incomplete");
      break;
    }
    check(hn_control_begin(&c, us) && c.confirmed == n, "premature confirmation");
    const auto frames = sweep(c, p, motors, us, false);
    check(!c.busy && c.confirmed == n + 1 && c.motion.answered == HN_ALL_AXES, "missing response");
    report(us + 320, n + 1, true);
    compare(p, cmd, motors, host);
    record(out, name, source, c, frames, host);
    us += !path && n + 1 == cycles ? 400 : 20000;
  }
  std::cout << name << ' ' << source
            << " confirmed=" << cycles << " GO exchanges=" << cycles * HN_AXES
            << (path ? " step 5 rejected by MCU" : " IF-21 CUT")
            << " invalid FB=12 brake replies=12\n";
}
}  // namespace

int main(int argc, char **argv) {
  try {
    check(argc == 2 || argc == 3, "usage: host_replay OUTPUT.jsonl [TRACE]");
    if (argc == 3 && std::filesystem::exists(argv[1]))
      check(!std::filesystem::equivalent(argv[1], argv[2]), "output would overwrite trace");
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(argv[1]);
    for (const auto board : {HN_PCBA, HN_R7}) {
      replay(board, nullptr, out);
      if (argc == 3) replay(board, argv[2], out);
    }
    out.close();
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
