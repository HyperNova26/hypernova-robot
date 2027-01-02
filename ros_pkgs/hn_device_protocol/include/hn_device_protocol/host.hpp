// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include <hn_interfaces/msg/joint_command.hpp>
#include <hn_link.h>

namespace hn_device_protocol {

using Command = hn_interfaces::msg::JointCommand;

// Simulation fixtures only. Calibration identifies a mapping. IF-12 quantities
// stay on the joint side, so this adapter never applies a rotor conversion.
struct Axis {
  std::string name;
  std::string bus;
  std::uint8_t motor_id{};
  std::int8_t direction{};
  std::int32_t zero_mrad{};
  std::uint16_t gear_centi{};
};

struct Scale {
  std::uint16_t position{}, velocity{}, effort{}, kp{}, kd{};
};

struct Profile {
  std::uint8_t board{};
  std::uint32_t config{};
  std::uint8_t units{};
  std::array<Axis, HN_AXES> axes{};
  Scale scale{};
};

// Canonical wire order is FL, FR, RL, RR with hip, thigh, calf within each leg.
// An unsupported board returns an invalid profile.
Profile profile(std::uint8_t board);
bool valid_profile(const Profile & manifest);

inline constexpr std::uint32_t max_beacon_age_ms = 50;

struct Beacon {
  hn_identity identity{};
  std::uint32_t mcu_ms{};
  std::uint64_t received_ms{};
};

// All times except mcu_ms are on the same host monotonic clock. The source
// timestamp belongs to the original approval, never to the time of a retry.
struct Timing {
  std::uint64_t source_ms{};
  std::uint32_t ttl_ms{};
  std::uint64_t now_ms{};
  Beacon beacon{};
};

struct Batch {
  std::array<hn_frame, HN_LEGS> frames{};
  std::size_t count{};
  std::uint32_t deadline_ms{};   // MCU clock, fixed on first encoding.
  std::uint64_t host_expiry_ms{};
  std::uint64_t source_ms{};
  std::uint64_t created_ms{};
};

enum class Error { Ok, Profile, Identity, Mode, Shape, Name, Value, Time, Beacon, Encode };

// One fresh sequence per call. Failure clears out, including any previous frames.
[[nodiscard]] Error encode_command(const Profile & manifest, const hn_identity & identity,
                                  std::uint32_t seq, const Command & command,
                                  const Timing & timing, Batch & out);

// SIM extension. Reference the previous confirmed group without issuing a
// command or a new lease. Only the MCU can decide to enter local control.
[[nodiscard]] Error encode_handover(const Profile & manifest, const hn_identity & identity,
                                   std::uint32_t confirmed, hn_frame & out);

// Retry an ACTIVE batch verbatim, with the original source and TTL and the latest
// beacon. Re-encoding an existing sequence against a newer clock is forbidden.
[[nodiscard]] bool can_retry(const Batch & batch, const Timing & timing);

}  // namespace hn_device_protocol
