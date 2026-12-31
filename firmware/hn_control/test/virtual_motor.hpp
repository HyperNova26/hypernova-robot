// SPDX-License-Identifier: Apache-2.0
#ifndef HN_TEST_VIRTUAL_MOTOR_HPP
#define HN_TEST_VIRTUAL_MOTOR_HPP

#include <cstddef>
#include <cstdint>

namespace m22 {

// GO wire quantities on the rotor side, in rad, rad/s and N m.
struct RotorCommand {
  std::uint8_t id{}, mode{};
  double q{}, dq{}, tau{}, kp{}, kd{};
};

// One in-memory endpoint per bus and ID. No serial I/O or clock access.
// A valid request advances this fixture once, even if the harness drops its reply.
struct VirtualMotor {
  std::uint8_t id{};
  double q{}, dq{}, tau{};
  RotorCommand last{};
  unsigned received{};

  // Inject a three-bit motor error in an otherwise valid response.
  // Bad requests leave both the endpoint and the response buffer unchanged.
  bool exchange(const std::uint8_t *tx, std::size_t tx_len,
                std::uint8_t *rx, std::size_t rx_len, std::uint8_t error = 0);
};

// For injecting internally consistent ID, mode and sensor faults in a 16-byte reply.
void seal_feedback(std::uint8_t rx[16]);

}  // namespace m22
#endif
