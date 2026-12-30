// SPDX-License-Identifier: Apache-2.0
#ifndef HN_MAPPING_H
#define HN_MAPPING_H

#include <stddef.h>

#include "hn_link.h"

#ifdef __cplusplus
extern "C" {
#endif

// Synthetic IF-12 fixtures only. These values are not hardware calibrations.
typedef struct {
    const char *bus;
    uint8_t motor_id;
    int8_t direction;
    int32_t zero_mrad;
    uint16_t gear_centi;
} hn_axis_mapping;

// FL, FR, RL, RR with hip, thigh, calf per leg. Returns NULL for an unknown
// board/config pair or slot. The returned entry has static, read-only storage.
const hn_axis_mapping *hn_lookup_axis(uint8_t board, uint32_t config, size_t slot);

#ifdef __cplusplus
}
#endif
#endif
