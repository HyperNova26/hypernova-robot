// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "hn_device/bench.hpp"

namespace hn_device {

// Copy a capture descriptor at receipt. No file descriptor or write callback is
// passed to the observer. Epoch and capture time belong to the input queue.
struct CapturedFd {
  hn_frame payload{};
  std::uint64_t captured_us{};
  std::uint32_t epoch{};
  std::uint8_t dlc{};
  bool fd{}, extended{}, remote{}, error{};
};

struct BenchBinding {
  hn_identity identity{};
  std::array<std::string, HN_LEGS> ports{};
  unsigned leg{};
  std::uint32_t epoch{};
  bool simulation{}, listen_only{}, motor_output_isolated{};
  std::uint32_t output_enables{};
};

class BenchRx {
public:
  BenchRx(const BenchBinding & binding, std::uint64_t started_us);
  bool ingest(const CapturedFd & input, std::uint64_t now_us);
  Bench::Fields snapshot(std::uint64_t now_us);
  void disconnect();

private:
  bool advance(std::uint64_t now_us);
  const BenchBinding binding_;
  const std::uint64_t started_us_;
  std::uint64_t last_us_, last_capture_us_{};
  bool closed_{};
  Bench observer_;
};

}  // namespace hn_device
