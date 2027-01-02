// SPDX-License-Identifier: Apache-2.0
// An offline, stdin-only virtual bus. Every output line is a diagnostic.
#include "hn_device/bench_rx.hpp"
#include "hn_bench_rx.h"

#include <charconv>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace {
using namespace hn_device;

template<class T> T number(std::istream & in, int base = 10) {
  std::string word;
  T value{};
  if (!(in >> word)) throw std::invalid_argument("missing number");
  const auto end = word.data() + word.size();
  const auto parsed = std::from_chars(word.data(), end, value, base);
  if (parsed.ec != std::errc{} || parsed.ptr != end) throw std::invalid_argument("invalid number");
  return value;
}

std::string word(std::istream & in) {
  std::string out;
  if (!(in >> out)) throw std::invalid_argument("missing field");
  return out;
}

void finish(std::istream & in) {
  std::string extra;
  if (in >> extra) throw std::invalid_argument("trailing data");
}

hn_uart_id port(const std::string & name) {
  const std::string ports[] = {"USART1", "USART2", "USART3", "UART4", "UART5"};
  for (unsigned i = 0; i < 5; ++i) if (ports[i] == name) return static_cast<hn_uart_id>(i+1);
  return HN_UART_NONE;
}

template<size_t N> unsigned bytes(std::istream & in, std::uint8_t (&out)[N]) {
  auto hex = word(in);
  finish(in);
  if (hex.size() % 2 || hex.size() > 2*N) throw std::invalid_argument("payload length");
  for (size_t i = 0; i < hex.size(); i += 2) {
    const char *end = hex.data()+i+2;
    const auto p = std::from_chars(end-2, end, out[i/2], 16);
    if (p.ec != std::errc{} || p.ptr != end) throw std::invalid_argument("payload hex");
  }
  return hex.size()/2;
}

void observe(BenchRx & jetson, hn_bench_rx & mcu, std::istream & in) {
  const auto op = word(in);
  const auto now = number<std::uint64_t>(in);
  if (op == "SNAP" || op == "LOST") {
    finish(in);
    if (op == "LOST") jetson.disconnect();
  } else {
    const auto epoch = number<std::uint32_t>(in);
    const auto captured = number<std::uint64_t>(in);
    if (op == "DMA") {
      const auto p = port(word(in));
      const auto error = number<unsigned>(in);
      std::uint8_t data[HN_MOTOR_RX_LEN]{};
      auto length = bytes(in, data);
      hn_bench_sample sample{};
      bool ok = hn_bench_dma(&mcu, epoch, p, error, data, length, captured, now, &sample);
      const auto & v = sample.value;
      std::cout << "DMA " << ok << ' ' << +sample.slot << ' ' << +sample.mode << ' '
                << v.q_mrad << ' ' << v.dq_mrad_s << ' ' << v.tau_mNm << ' '
                << v.temp_deci_c << ' ' << v.fault << '\n';
      return;
    }
    if (op != "FD") throw std::invalid_argument("unknown operation");
    CapturedFd frame{};
    frame.epoch = epoch;
    frame.captured_us = captured;
    frame.payload.id = number<std::uint16_t>(in);
    frame.dlc = number<std::uint8_t>(in);
    const auto flags = number<unsigned>(in);
    frame.fd = flags & 1;
    frame.extended = flags & 2;
    frame.remote = flags & 4;
    frame.error = flags & ~7u;
    frame.payload.len = bytes(in, frame.payload.data);
    std::cout << "FD " << jetson.ingest(frame, now) << '\n';
    return;
  }
  const auto s = jetson.snapshot(now);
  std::cout << "SNAP";
  for (const auto key : {"link", "status.state", "stop", "capture_closed", "unexpected_activity",
                         "estop_latched", "faults_latched", "capture_epoch", "status.captured_ms",
                         "estop", "contactor", "bus_volts", "battery_fraction"}) {
    std::cout << ' ' << (s.at(key).empty() ? "-" : s.at(key));
  }
  for (const auto joint : {"hip", "thigh", "calf"}) {
    for (const auto key : {"state", "position", "velocity", "effort", "temperature", "fault"}) {
      const auto & v = s.at(std::string(joint) + "." + key);
      std::cout << ' ' << (v.empty() ? "-" : v);
    }
  }
  std::cout << '\n';
}
}  // namespace

int main() try {
  std::string line;
  if (!std::getline(std::cin, line)) throw std::invalid_argument("empty capture");
  std::istringstream in(line);
  BenchBinding b{};
  hn_bench_config c{};
  b.simulation = c.simulation = word(in) == "SIM";
  b.listen_only = c.listen_only = word(in) == "LISTEN_ONLY";
  b.motor_output_isolated = c.motor_output_isolated = word(in) == "ISOLATED";
  b.output_enables = c.output_enables = number<std::uint32_t>(in);
  b.identity.board = number<std::uint8_t>(in, 16);
  b.identity.config = number<std::uint32_t>(in, 16);
  b.identity.host_boot = number<std::uint32_t>(in);
  b.identity.mcu_boot = number<std::uint32_t>(in);
  b.identity.generation = number<std::uint32_t>(in);
  c.id = b.identity;
  b.leg = c.leg = number<unsigned>(in);
  for (unsigned i = 0; i < HN_LEGS; ++i) c.ports[i] = port(b.ports[i] = word(in));
  c.baud = number<std::uint32_t>(in);
  c.timer_hz = number<std::uint32_t>(in);
  b.epoch = c.epoch = number<std::uint32_t>(in);
  const auto start = number<std::uint64_t>(in);
  finish(in);
  hn_bench_rx rx{};
  bool stm32 = hn_bench_open(&rx, &c, start);
  BenchRx observer(b, start);
  if (!stm32) throw std::invalid_argument("invalid STM32 capture settings");
  while (std::getline(std::cin, line)) {
    std::istringstream record(line);
    observe(observer, rx, record);
  }
  return std::cin.eof() && std::cout.good() ? 0 : 1;
} catch (const std::exception & e) {
  std::cerr << "Rejected passive SIM input: " << e.what() << '\n';
  return 2;
}
