// SPDX-License-Identifier: Apache-2.0
// IF-12 v1 simulation contract. No HAL, CAN socket, power or motor operations.
#ifndef HN_LINK_H
#define HN_LINK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    HN_VERSION = 1, HN_UNITS = 1, HN_LEN = 64, HN_LEGS = 4, HN_AXES = 12,
    HN_PCBA = 0x81, HN_R7 = 0x82, HN_ACTIVE = 0xa5, HN_MAX_TTL_MS = 100,
    HN_STOP = 0x10, HN_CMD = 0x11, HN_HOST_HB = 0x12,
    // Optional SIM handover. seq refers to the last confirmed CMD, never a new grant.
    HN_HANDOVER = 0x13, HN_HANDOVER_ID = 0x081,
    HN_STATUS = 0x20, HN_FB = 0x21, HN_IMU = 0x22,
    HN_ESTOP = 1, HN_CONTACTOR = 2, HN_DOCKED = 4, HN_CHARGING = 8,
    HN_VMOT = 16, HN_BATTERY = 32
};

#define HN_CONFIG_PCBA UINT32_C(0x50434201)
#define HN_CONFIG_R7 UINT32_C(0x52370001)

// Local observer namespace only. Never give a drive receiver this identity.
#ifdef HN_L3_OBSERVER
#define HN_L3 UINT8_C(0x83)
#define HN_CONFIG_L3 UINT32_C(0x4c330001)
#endif

// Distinct wire identity for the memory-only L3 controller fixture. Neither
// the passive observer nor the PCBA/R7 build accepts these frames.
#ifdef HN_L3_SIM_DRIVE
#ifdef HN_L3_OBSERVER
#error "L3 capture and simulated drive are separate images"
#endif
#define HN_L3_SIM UINT8_C(0x84)
#define HN_CONFIG_L3_SIM UINT32_C(0x4c335301)
#endif

typedef struct { uint16_t id; uint8_t len; uint8_t data[HN_LEN]; } hn_frame;

typedef struct {
    uint8_t board;
    uint32_t config, host_boot, mcu_boot, generation;
} hn_identity;

typedef struct {
    int16_t q_mrad, dq_mrad_s, tau_mNm;
    uint16_t kp_centi, kd_milli;
} hn_target;

typedef struct {
    int16_t q_mrad, dq_mrad_s, tau_mNm, temp_deci_c;
    uint16_t fault;
} hn_feedback_axis;

typedef struct {
    uint32_t mcu_ms, accepted, applied;
    uint16_t valid, flags, bus_mv, battery_permille;
    uint32_t fault_bits;
    uint8_t rejection;
} hn_status;

typedef struct {
    hn_identity identity;
    uint32_t seq;
    uint8_t kind, part, mode;
    union {
        struct { uint32_t deadline_ms; hn_target axes[3]; uint16_t group_crc; } cmd;
        struct { uint32_t mcu_ms; hn_feedback_axis axes[3]; uint8_t valid; } fb;
        hn_status status;
        struct { uint32_t mcu_ms; int16_t values[6]; uint8_t valid; } imu;
    } body;
} hn_message;

// 11-bit IDs STOP 080, HANDOVER 081, HOST_HB 100, STATUS 110, CMD 120+part, FB 130+part, IMU 140.
// All multibyte fields LE. See README for offsets. Two SIM drive boards, nonzero
// config/boots/generation/seq. Validate group CRC (including zero) at assembly.
// The isolated L3 observer accepts only its own STATUS and FB observations.
// STATUS valid <=63, flags <=15, battery <=1000. FB valid <=7, IMU valid <=1.
// CRC-16/CCITT-FALSE. No C struct image is ever sent on the wire.
uint16_t hn_crc16(const uint8_t *bytes, uint32_t length);
uint16_t hn_group_crc(const hn_target axes[HN_AXES]);
bool hn_encode(const hn_message *message, hn_frame *frame);
bool hn_decode(const hn_frame *frame, hn_message *message);

#ifdef __cplusplus
}
#endif
#endif
