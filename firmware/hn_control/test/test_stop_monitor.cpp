// SPDX-License-Identifier: Apache-2.0
#include "hn_stop_monitor.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error(#expr); } while (0)
constexpr uint64_t start = 4500000, end = start + HN_STOP_WINDOW_US;
constexpr uint32_t generation = 7;

hn_stop_monitor begin(bool normal = true) {
  hn_stop_monitor m{};
  CHECK(hn_stop_begin(&m, start, generation, normal));
  return m;
}

hn_stop_sample sample(unsigned index) {
  hn_stop_sample s{};
  s.us = start + index * HN_STOP_STEP_US;
  s.axes = 0xfff;
  s.feet = 0xf;
  s.valid = s.in_limits = true;
  s.dq[0] = -.02;
  s.dq[11] = .02;
  return s;
}

void fill(hn_stop_monitor &m, unsigned count = HN_STOP_SAMPLES) {
  for (unsigned i = m.samples; i < count; ++i) {
    auto s = sample(i);
    hn_stop_observe(&m, &s, s.us);
  }
}

void normal_hold() {
  auto m = begin();
  fill(m, 400);
  CHECK(m.state == HN_STOP_PENDING && !m.confirmed_us);
  fill(m, 401);
  CHECK(m.state == HN_STOP_SUPPORTED && m.confirmed_us == start + 500000);
  CHECK(!hn_stop_restart(&m, m.confirmed_us, generation + 1, true));
  fill(m);
  CHECK(m.confirmed_us == start + 500000 && m.samples == 4001);
  CHECK(!hn_stop_restart(&m, end, generation + 1, false));
  CHECK(!hn_stop_restart(&m, end, 0, true));
  CHECK(!hn_stop_restart(&m, end, generation - 1, true));
  CHECK(!hn_stop_restart(&m, end, generation, true));
  CHECK(hn_stop_restart(&m, end, generation + 1, true));
  CHECK(m.state == HN_STOP_CONSUMED);
  CHECK(!hn_stop_restart(&m, end, generation + 2, true));
  CHECK(!hn_stop_begin(&m, end, generation + 1, true));
}

void dwell_and_timeout() {
  // Before the first confirmation normal deceleration may still be underway.
  auto decelerating = begin();
  fill(decelerating, HN_STOP_DWELL - 1);
  auto moving = sample(HN_STOP_DWELL - 1);
  moving.speed_xy = .03;
  CHECK(hn_stop_observe(&decelerating, &moving, moving.us) == HN_STOP_PENDING);
  fill(decelerating);
  CHECK(!decelerating.fault_latched && hn_stop_restart(&decelerating, end, generation + 1, true));

  auto quiet = begin();
  fill(quiet, 3599);
  for (int i = 0; i < 18; ++i) {
    auto m = quiet;
    auto s = sample(3599);
    switch (i) {
      case 0: s.speed_xy = .02; break;
      case 1: s.vz = -.02; break;
      case 2: s.wx = .05; break;
      case 3: s.wy = -.05; break;
      case 4: s.wz = .05; break;
      case 5: s.feet = 7; break;
      default: s.dq[i - 6] = -.02001;
    }
    CHECK(hn_stop_observe(&m, &s, s.us) == HN_STOP_PENDING && !m.confirmed_us);
    auto late = m;
    fill(m);
    CHECK(m.state == HN_STOP_SUPPORTED && m.confirmed_us == end);
    CHECK(m.fault_latched && !hn_stop_restart(&m, end, generation + 1, true));
    CHECK(!hn_stop_restart(&m, end, generation + 2, true));
    s.us += HN_STOP_STEP_US;
    CHECK(hn_stop_observe(&late, &s, s.us) == HN_STOP_PENDING);
    fill(late);
    CHECK(late.state == HN_STOP_TIMEOUT && !late.confirmed_us);
    CHECK(!hn_stop_restart(&late, end, generation + 1, true));
    CHECK(hn_stop_observe(&late, &s, s.us) == HN_STOP_TIMEOUT);
  }
}

void renewed_motion() {
  // Lose any single contact immediately after confirmation, then settle again
  // for over four seconds. Only a separate observation may permit a restart.
  for (unsigned leg = 0; leg < 4; ++leg) {
    auto m = begin();
    fill(m, HN_STOP_DWELL);
    auto s = sample(HN_STOP_DWELL);
    s.feet ^= 1u << leg;
    CHECK(hn_stop_observe(&m, &s, s.us) == HN_STOP_PENDING);
    CHECK(m.fault_latched && !m.confirmed_us && !m.consecutive);
    fill(m);
    CHECK(m.state == HN_STOP_SUPPORTED && m.confirmed_us == s.us + HN_STOP_DWELL * HN_STOP_STEP_US);
    CHECK(!hn_stop_restart(&m, end, generation + 1, true));
    CHECK(!hn_stop_begin(&m, end, generation + 1, true));
  }
}

void invalid_assessment() {
  auto final = begin();
  fill(final);
  for (int i = 0; i < 8; ++i) {
    auto m = final;
    switch (i) {
      case 0: m.generation = 0; break;
      case 1: ++m.samples; break;
      case 2: m.consecutive = HN_STOP_DWELL - 1; break;
      case 3: ++m.consecutive; break;
      case 4: ++m.confirmed_us; break;
      case 5: --m.last_us; break;
      case 6: m.state = HN_STOP_PENDING; break;
      case 7: m.request_us = UINT64_MAX; break;
    }
    CHECK(!hn_stop_restart(&m, end, generation + 1, true));
    CHECK(m.state == HN_STOP_INVALID && !m.confirmed_us && m.fault_latched);
  }
  auto m = begin();
  fill(m, 10);
  m.consecutive = 11;
  auto s = sample(10);
  CHECK(hn_stop_observe(&m, &s, s.us) == HN_STOP_INVALID);
  m.state = HN_STOP_IDLE;
  CHECK(!hn_stop_begin(&m, end, generation + 1, true));
}

void probe_clock() {
  auto m = begin();
  fill(m, 401);
  const auto checked = m.confirmed_us + 100;
  CHECK(!hn_stop_restart(&m, checked, generation + 1, true));
  auto reversed = m;
  CHECK(!hn_stop_restart(&reversed, checked - 1, generation + 1, true));
  CHECK(reversed.state == HN_STOP_INVALID && reversed.fault_latched);
  fill(reversed);
  CHECK(!hn_stop_restart(&reversed, end, generation + 1, true));
  fill(m);
  CHECK(hn_stop_restart(&m, end, generation + 1, true));

  for (const uint64_t first : {uint64_t{0}, UINT64_MAX - HN_STOP_WINDOW_US}) {
    hn_stop_monitor edge{};
    CHECK(hn_stop_begin(&edge, first, generation, true));
    for (unsigned i = 0; i < HN_STOP_SAMPLES; ++i) {
      auto s = sample(i);
      s.us = first + i * HN_STOP_STEP_US;
      hn_stop_observe(&edge, &s, s.us);
    }
    CHECK(hn_stop_restart(&edge, first + HN_STOP_WINDOW_US, generation + 1, true));
  }
}

void adverse_evidence() {
  auto ready = begin();
  fill(ready, 401);
  for (int i = 0; i < 17; ++i) {
    auto m = ready;
    auto s = sample(401);
    auto now = s.us;
    switch (i) {
      case 0: s.trunk_contact = true; break;
      case 1: s.self_contact = true; break;
      case 2: s.in_limits = false; break;
      case 3: s.valid = false; break;
      case 4: s.axes = 0x7ff; break;
      case 5: s.feet = 0xff; break;
      case 6: s.speed_xy = -.001; break;
      case 7: s.speed_xy = NAN; break;
      case 8: s.vz = INFINITY; break;
      case 9: s.wx = -INFINITY; break;
      case 10: s.wy = NAN; break;
      case 11: s.wz = NAN; break;
      case 12: s.dq[11] = NAN; break;
      case 13: --s.us; break;
      case 14: ++s.us; break;
      case 15: s.us = now = sample(400).us; break;
      case 16: s.us = now = sample(402).us; break;
    }
    const auto state = i < 3 ? HN_STOP_UNSAFE : HN_STOP_INVALID;
    CHECK(hn_stop_observe(&m, &s, now) == state && m.fault_latched && !m.confirmed_us);
    s = sample(401);
    CHECK(hn_stop_observe(&m, &s, s.us) == state);
    CHECK(!hn_stop_begin(&m, end, generation + 1, true));
    CHECK(!hn_stop_restart(&m, end, generation + 1, true));
  }
}

void fault_and_staleness() {
  for (bool normal : {false, true}) {
    auto m = begin(normal);
    auto s = sample(0);
    s.fault = normal;  // A transient fault also vetoes an initially normal hold.
    hn_stop_observe(&m, &s, s.us);
    fill(m);
    CHECK(m.state == HN_STOP_SUPPORTED && m.fault_latched);
    CHECK(!hn_stop_restart(&m, end, generation + 1, true));
  }
  auto m = begin();
  fill(m, 4000);
  CHECK(!hn_stop_restart(&m, end, generation + 1, true));
  fill(m);
  auto reverse = m;
  CHECK(!hn_stop_restart(&reverse, end - 1, generation + 1, true));
  CHECK(!hn_stop_restart(&m, end + 1, generation + 1, true));
  CHECK(m.state == HN_STOP_INVALID && reverse.state == HN_STOP_INVALID);
  CHECK(!hn_stop_restart(&m, end, generation + 1, true));
  m = begin();
  CHECK(hn_stop_observe(&m, nullptr, start) == HN_STOP_INVALID);
  hn_stop_monitor idle{};
  CHECK(!hn_stop_begin(&idle, UINT64_MAX, generation, true));
  CHECK(!hn_stop_begin(&idle, start, 0, true));
  CHECK(!hn_stop_restart(&idle, end, generation + 1, true));
}
}  // namespace

int main() {
  normal_hold();
  dwell_and_timeout();
  renewed_motion();
  invalid_assessment();
  probe_clock();
  adverse_evidence();
  fault_and_staleness();
  std::cout << "M23.1 stop monitor passed dwell, timeouts, evidence and restart interlocks\n";
}
