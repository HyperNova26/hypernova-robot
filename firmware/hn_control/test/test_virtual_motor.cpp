// SPDX-License-Identifier: Apache-2.0
#include "virtual_motor.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using Request = std::array<std::uint8_t, 17>;
using Reply = std::array<std::uint8_t, 16>;

void check(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}

// Independent fixtures: +/-1000 angular ticks, kp = 1.0, other fields zero.
constexpr Request positive{
  0xfe, 0xee, 0x12, 0, 0, 0, 0, 0xe8, 3, 0, 0, 0, 5, 0, 0, 0x63, 0xd6};
constexpr Request negative{
  0xfe, 0xee, 0x11, 0, 0, 0, 0, 0x18, 0xfc, 0xff, 0xff, 0, 5, 0, 0, 0xda, 0x1d};
constexpr Reply forward{
  0xfd, 0xee, 0x12, 0x31, 0, 0xc3, 0, 0xf4, 1, 0, 0, 32, 0, 0, 0x85, 0x2e};
constexpr Reply reverse{
  0xfd, 0xee, 0x11, 0xcf, 0xff, 0x3d, 0xff, 0x0c, 0xfe, 0xff, 0xff, 31, 0, 0, 0x42, 0x47};

void feedback() {
  m22::VirtualMotor motor{2};
  Reply reply{};
  check(motor.exchange(positive.data(), 17, reply.data(), 16) && reply == forward,
        "positive response, including CRC");
  check(motor.last.q == 2 * motor.q && motor.dq > 0 && motor.last.kp == 1,
        "first response must lag the request");
  check(motor.exchange(positive.data(), 17, reply.data(), 16) &&
        motor.q > motor.last.q / 2 && motor.q < motor.last.q, "position carries over");
  const double before = motor.q;
  check(motor.exchange(positive.data(), 17, reply.data(), 16, 4) &&
        motor.q == before && motor.dq == 0 && motor.tau == 0 && reply[12] == 4 &&
        motor.received == 3, "motor error");
  m22::VirtualMotor other{1};
  check(other.exchange(negative.data(), 17, reply.data(), 16) && reply == reverse,
        "negative response, including CRC");
  reply[14] ^= 0x80;
  m22::seal_feedback(reply.data());
  check(reply == reverse, "resealing after fault injection");
}

void sdk_vectors() {
  // Reference commands from the pinned GO host test at 44c6847.
  constexpr Request command{
    0xfe, 0xee, 0x13, 0x80, 1, 0xad, 0xf9, 0x7d, 0xfb, 0, 0, 0x80, 0, 0x19, 0, 0x7c, 0xd3};
  constexpr Request brake{
    0xfe, 0xee, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x65, 0x23};
  Reply reply{};
  m22::VirtualMotor motor{3};
  check(motor.exchange(command.data(), 17, reply.data(), 16), "SDK FOC frame");
  const auto &cmd = motor.last;
  check(cmd.mode == 1 && cmd.id == 3 && cmd.tau == 1.5 && cmd.kp == 0.1 &&
        cmd.kd == 25 / 1280.0 && std::abs(cmd.q - 12.345) < 0.0002 &&
        std::abs(cmd.dq + 6.28 * 6.33) < 0.025 && motor.dq == 80, "rotor units");
  m22::VirtualMotor stopped{0, -2.5, 10, -2};
  check(stopped.exchange(brake.data(), 17, reply.data(), 16) && stopped.q == -2.5 &&
        stopped.dq == 0 && stopped.tau == 0 && reply[2] == 0, "brake frame");
}

void rejects() {
  constexpr Request calibrate{
    0xfe, 0xee, 0x22, 0, 0, 0, 0, 0xe8, 3, 0, 0, 0, 5, 0, 0, 0x13, 0x39};
  constexpr Request reserved{
    0xfe, 0xee, 0x82, 0, 0, 0, 0, 0xe8, 3, 0, 0, 0, 5, 0, 0, 0x11, 0x4a};
  m22::VirtualMotor motor{2, 0.5};
  Reply reply = reverse;
  for (const auto &bad : {negative, calibrate, reserved}) {
    check(!motor.exchange(bad.data(), 17, reply.data(), 16), "ID, mode, or reserved bit");
  }
  for (std::size_t i = 0; i < 17 * 8; ++i) {
    auto corrupted = positive;
    corrupted[i / 8] ^= static_cast<std::uint8_t>(1u << (i % 8));
    check(!motor.exchange(corrupted.data(), 17, reply.data(), 16), "single bit corruption");
  }
  check(!motor.exchange(nullptr, 17, reply.data(), 16) &&
        !motor.exchange(positive.data(), 17, nullptr, 16) &&
        !motor.exchange(positive.data(), 16, reply.data(), 16) &&
        !motor.exchange(positive.data(), 17, reply.data(), 15) &&
        !motor.exchange(positive.data(), 17, reply.data(), 16, 8), "invalid exchange arguments");
  check(motor.received == 0 && motor.q == 0.5 && reply == reverse, "no state change or reply");
}
}  // namespace

int main() {
  feedback();
  sdk_vectors();
  rejects();
  std::cout << "Virtual GO motor passed signed feedback, lag, error, FOC, brake and invalid frames\n";
}
