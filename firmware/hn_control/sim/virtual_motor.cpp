// SPDX-License-Identifier: Apache-2.0
#include "virtual_motor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace m22 {
namespace {
using std::uint8_t;
using std::uint16_t;
using std::uint32_t;

// Independent GO-M8010-6 peer. Match the SDK's truncated 2*pi on the wire.
constexpr double turn = 6.28318;
constexpr double angle_unit = turn / 32768.0;
constexpr double speed_unit = turn / 256.0;

// CRC-16/KERMIT, reflected 0x1021 with initial value 0, four bits at a time.
uint16_t crc(const uint8_t *data, std::size_t size) {
  uint16_t value = 0;
  for (std::size_t i = 0; i < size; ++i) {
    value ^= data[i];
    for (int nibble = 0; nibble < 2; ++nibble) {
      value = static_cast<uint16_t>((value >> 4) ^ ((value & 15u) * 0x1081u));
    }
  }
  return value;
}

uint16_t word(const uint8_t *p) {
  return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

// Explicit two's complement, independent of the host's signed conversions.
double signed_value(uint32_t raw, unsigned bits) {
  const auto range = std::int64_t{1} << bits;
  return static_cast<double>(raw >= range / 2 ? raw - range : raw);
}

void put(uint8_t *p, uint16_t value) {
  p[0] = static_cast<uint8_t>(value);
  p[1] = static_cast<uint8_t>(value >> 8);
}
}  // namespace

void seal_feedback(uint8_t rx[16]) {
  put(rx + 14, crc(rx, 14));
}

bool VirtualMotor::exchange(const uint8_t *tx, std::size_t tx_len,
                            uint8_t *rx, std::size_t rx_len, uint8_t error, std::uint64_t now_us) {
  if (!tx || !rx || tx_len != 17 || rx_len != 16 || error > 7 || id >= 15 ||
      tx[0] != 0xfe || tx[1] != 0xee || (tx[2] & 15u) != id ||
      (tx[2] >> 4) > 1 || crc(tx, 15) != word(tx + 15)) {
    return false;
  }
  const uint32_t angle = word(tx + 7) | (uint32_t{word(tx + 9)} << 16);
  const RotorCommand cmd{
    id, static_cast<uint8_t>(tx[2] >> 4),
    signed_value(angle, 32) * angle_unit,
    signed_value(word(tx + 5), 16) * speed_unit,
    signed_value(word(tx + 3), 16) / 256.0,
    word(tx + 11) / 1280.0, word(tx + 13) / 1280.0
  };

  // Timing tests may dispatch in under a millisecond. Do not advance
  // the simulated motor by an entire policy tick for those transfers.
  if (now_us && now_us < previous_us) return false;
  // This peer advances by at most one sample. In particular, a new FOC
  // command cannot act retroactively during a multi-second brake interval.
  const double dt = now_us && previous_us ? std::min(.020, (now_us - previous_us) * 1e-6) : .020;
  // Track half the position error per 20 ms. Bound rotor speed and effort so
  // the synthetic gearbox (6.33) also fits IF-12 joint-side feedback fields.
  const bool active = cmd.mode == 1 && error == 0;
  const double speed = active ? std::clamp((cmd.q - q) * 25.0, -80.0, 80.0) : 0.0;
  const double effort = active ? std::clamp(cmd.tau + cmd.kp * (cmd.q - q) +
                                            cmd.kd * (cmd.dq - dq), -3.0, 3.0) : 0.0;
  const double position = q + dt * speed;
  const double count = std::round(position / angle_unit);
  if (!std::isfinite(count) || !std::isfinite(effort) ||
      count < std::numeric_limits<std::int32_t>::min() ||
      count > std::numeric_limits<std::int32_t>::max()) {
    return false;
  }

  ++received;
  previous_us = now_us;
  last = cmd;
  q = position;
  dq = speed;
  tau = effort;
  const auto ticks = static_cast<uint32_t>(static_cast<std::int32_t>(count));
  rx[0] = 0xfd;
  rx[1] = 0xee;
  rx[2] = static_cast<uint8_t>(id | (cmd.mode << 4));
  put(rx + 3, static_cast<uint16_t>(std::lround(tau * 256.0)));
  put(rx + 5, static_cast<uint16_t>(std::lround(dq / speed_unit)));
  put(rx + 7, static_cast<uint16_t>(ticks));
  put(rx + 9, static_cast<uint16_t>(ticks >> 16));
  rx[11] = static_cast<uint8_t>(30 + id);
  put(rx + 12, error);  // force = 0
  seal_feedback(rx);
  return true;
}
}  // namespace m22
