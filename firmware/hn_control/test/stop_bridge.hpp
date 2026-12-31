// SPDX-License-Identifier: Apache-2.0
#ifndef HN_TEST_STOP_BRIDGE_HPP
#define HN_TEST_STOP_BRIDGE_HPP

#include "hn_control.h"

#include <charconv>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

// Offline SIM replay only. No controller takes commands from this observer.
class M231Observer {
public:
  bool assess(std::istream &in, uint64_t us, const hn_control &c) {
    if (used_) throw std::invalid_argument("repeated assessment");
    used_ = true;
    const bool normal = flag(in);
    const auto generation = c.rx.identity.generation;
    if (us < HN_STOP_WINDOW_US || c.now_us != us || generation != 1 || !c.confirmed ||
        c.busy || c.rx.bound != (c.stop == HN_RUN) ||
        (normal && (!c.rx.active || c.interlocked || c.stop != HN_RUN ||
                    c.confirmed != c.rx.accepted || c.rx.active_until <= us / 1000)))
      throw std::invalid_argument("assessment session");

    hn_recovery observed{c.rx.identity, {}};
    auto &m = observed.monitor;
    const auto start = us - HN_STOP_WINDOW_US;
    if (!hn_stop_begin(&m, start, generation, normal)) throw std::invalid_argument("start");
    bool early = false;
    for (unsigned i = 0; i < HN_STOP_SAMPLES; ++i) {
      if (i + 1 == HN_STOP_SAMPLES) {
        auto prior = m;
        early = hn_stop_restart(&prior, us - HN_STOP_STEP_US, generation + 1, true);
      }
      hn_stop_sample s{};
      s.us = read<uint64_t>(in);
      s.axes = read<uint16_t>(in);
      s.feet = read<uint8_t>(in);
      s.valid = flag(in);
      s.in_limits = flag(in);
      s.trunk_contact = flag(in);
      s.self_contact = flag(in);
      s.fault = flag(in);
      s.speed_xy = scalar(in);
      s.vz = scalar(in);
      s.wx = scalar(in);
      s.wy = scalar(in);
      s.wz = scalar(in);
      for (auto &dq : s.dq) dq = scalar(in);
      // The expected observation clock is independent of each recorded timestamp.
      hn_stop_observe(&m, &s, start + i * HN_STOP_STEP_US);
    }
    if (!(in >> std::ws).eof()) throw std::invalid_argument("trailing assessment");

    // Exercise the real binding APIs on separate snapshots so a regression in
    // either check cannot mask the other or change the simulation controller.
    bool rebound = false;
    if (c.stop != HN_RUN) {
      auto fresh = c.rx.identity;
      ++fresh.generation;
      auto initial = c, recovery = c;
      auto evidence = observed;
      const bool bound = hn_control_bind(&initial, fresh, us);
      const bool rearmed = hn_control_rearm(&recovery, fresh, us, &evidence, true);
      rebound = bound || rearmed;
    }
    auto probe = m;
    const bool old = hn_stop_restart(&probe, us, generation, true);
    const bool automatic = hn_stop_restart(&probe, us, generation + 1, false);
    const bool eligible = hn_stop_restart(&probe, us, generation + 1, true);
    const bool repeat = hn_stop_restart(&probe, us, generation + 2, true);
    std::cout << std::boolalpha << "\"state\":\"" << name(m.state) << "\",\"confirmed_us\":" << m.confirmed_us
              << ",\"samples\":" << m.samples << ",\"fault_latched\":" << m.fault_latched
              << ",\"early\":" << early << ",\"old\":" << old << ",\"automatic\":" << automatic
              << ",\"eligible\":" << eligible << ",\"repeat\":" << repeat << ",\"rebound\":" << rebound << ',';
    return !early && !old && !automatic && !repeat && !rebound && (!eligible || normal);
  }

private:
  bool used_{};

  template<typename T>
  static T read(std::istream &in) {
    std::string word;
    if (!(in >> std::setw(65) >> word) || word.size() > 64)
      throw std::invalid_argument("assessment field");
    T value{};
    const auto end = word.data() + word.size();
    const auto parsed = std::from_chars(word.data(), end, value);
    if (parsed.ec != std::errc{} || parsed.ptr != end)
      throw std::invalid_argument("assessment number");
    return value;
  }

  static bool flag(std::istream &in) {
    const auto value = read<unsigned>(in);
    if (value > 1) throw std::invalid_argument("assessment flag");
    return value != 0;
  }

  static double scalar(std::istream &in) {
    const auto value = read<double>(in);
    if (!std::isfinite(value)) throw std::invalid_argument("assessment scalar");
    return value;
  }

  static const char *name(hn_stop_state state) {
    switch (state) {
      case HN_STOP_SUPPORTED: return "SUPPORTED";
      case HN_STOP_UNSAFE: return "UNSAFE";
      case HN_STOP_TIMEOUT: return "TIMEOUT";
      default: return "INVALID";
    }
  }
};

#endif
