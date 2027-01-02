// SPDX-License-Identifier: Apache-2.0
#include "hn_support_evidence.h"

#include <iostream>
#include <stdexcept>
#include <string>

namespace {
#define CHECK(x) do { if (!(x)) throw std::runtime_error( \
    std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #x); } while (0)

constexpr uint64_t now = 2000000;

// A board snapshot after a complete local HOLD round. Only MCU observables
// enter this test, including the case of a fully acknowledged brake sweep.
hn_board holding() {
  hn_board b{};
  auto &r = b.runtime;
  auto &s = b.support;
  r.halted = b.power_monitored = b.power_good = s.active = true;
  b.safety = HN_SAFETY_ALL;
  r.control.stop = HN_IO_FAULT;
  r.control.failed_slot = s.failed_slot = HN_NO_AXIS;
  r.serviced_us = b.power_us = b.safety_us = b.now_us = r.now_us = now;
  s.phase = HN_SUPPORT_HOLD;
  s.completed = 64;
  s.round.sent = s.round.answered = HN_ALL_AXES;
  s.round.started_us = now - 320;
  s.first_us = s.round.started_us - 63 * HN_SUPPORT_PERIOD_US;
  constexpr int16_t pose[] = {0, 810, -1500};
  for (unsigned i = 0; i < HN_AXES; ++i) {
    s.round.sent_us[i] = s.round.started_us + 110 * (i % 3);
    s.observed_us[i] = s.round.reply_us[i] = s.round.sent_us[i] + 100;
    s.samples[i].q_mrad = pose[i % 3];
  }
  return b;
}

hn_support_evidence expect(const hn_board &b, hn_evidence_state state, uint64_t at = now) {
  const auto e = hn_support_assess(&b, at);
  CHECK(e.state == state && !e.support_confirmed && !e.restart_allowed);
  return e;
}
}

int main() {
  CHECK(hn_support_assess(nullptr, now).state == HN_EVIDENCE_UNKNOWN);
  expect({}, HN_EVIDENCE_UNKNOWN);
  auto b = holding();
  CHECK(expect(b, HN_EVIDENCE_QUIET).fresh_axes == HN_ALL_AXES);
  b.runtime.control.stop = HN_CUT;
  expect(b, HN_EVIDENCE_INHIBITED);
  b.runtime.control.stop = HN_HOST_STOP;
  expect(b, HN_EVIDENCE_QUIET);
  expect(b, HN_EVIDENCE_INHIBITED, now - 1);
  expect(b, HN_EVIDENCE_INHIBITED, now + HN_WATCHDOG_US);
  b.support.phase = HN_SUPPORT_LOWER;
  expect(b, HN_EVIDENCE_STABILIZING);
  b = holding();
  b.power_us = now - HN_POWER_FRESH_US + 1;
  expect(b, HN_EVIDENCE_QUIET);
  --b.power_us;
  expect(b, HN_EVIDENCE_INHIBITED);
  b = holding();
  b.power_good = false;
  expect(b, HN_EVIDENCE_INHIBITED);
  b = holding();
  b.safety &= ~HN_CONTACTOR_CLOSED;
  expect(b, HN_EVIDENCE_INHIBITED);
  b = holding();
  b.safety_us = now - HN_POWER_FRESH_US + 1;
  expect(b, HN_EVIDENCE_QUIET);
  expect(b, HN_EVIDENCE_INHIBITED, now + 1);
  b = holding();
  b.runtime.control.interlocked = true;
  expect(b, HN_EVIDENCE_INHIBITED);
  b = holding();
  b.runtime.serviced_us = now - HN_WATCHDOG_US;
  expect(b, HN_EVIDENCE_INHIBITED);
  b = holding();
  b.runtime.control.rx.bound = true;
  expect(b, HN_EVIDENCE_INHIBITED);

  for (unsigned i = 0; i < HN_AXES; ++i) {
    const unsigned bit = 1u << i;
    b = holding();
    b.support.samples[i].dq_mrad_s = i % 2 ? -20 : 20;
    expect(b, HN_EVIDENCE_QUIET);
    b.support.samples[i].dq_mrad_s = i % 2 ? -21 : 21;
    expect(b, HN_EVIDENCE_STABILIZING);
    b.support.samples[i].fault = 1;
    CHECK(expect(b, HN_EVIDENCE_INHIBITED).fault_axes == bit);
    b = holding();
    b.support.samples[i].q_mrad = INT16_MAX;
    expect(b, HN_EVIDENCE_INHIBITED);
    b = holding();
    b.support.observed_us[i] = now - HN_SUPPORT_FRESH_US;
    CHECK(!(expect(b, HN_EVIDENCE_INHIBITED).fresh_axes & bit));
    b.support.observed_us[i] = now + 1;
    CHECK(!(expect(b, HN_EVIDENCE_INHIBITED).fresh_axes & bit));
    b = holding();
    b.support.round.answered &= ~bit;
    b.support.round.sent_us[i] = now - HN_REPLY_US + 1;
    expect(b, HN_EVIDENCE_STABILIZING);
    --b.support.round.sent_us[i];
    expect(b, HN_EVIDENCE_INHIBITED);
    b = holding();
    b.support.timeout_mask = bit;
    CHECK(expect(b, HN_EVIDENCE_INHIBITED).fault_axes == bit);
  }

  b = holding();
  b.support = {};
  b.runtime.control.brake.sent = b.runtime.control.brake.answered = HN_ALL_AXES;
  expect(b, HN_EVIDENCE_UNKNOWN);
  b.catch_requested = true;
  b.requested_us = now;
  expect(b, HN_EVIDENCE_INHIBITED);
  b.requested_us = now - 1000000;
  expect(b, HN_EVIDENCE_INHIBITED);
  b.runtime.control.brake_failed = 0x021;
  CHECK(expect(b, HN_EVIDENCE_INHIBITED).fault_axes == 0x021);
  std::cout << "M37 MCU support evidence passed\n";
}
