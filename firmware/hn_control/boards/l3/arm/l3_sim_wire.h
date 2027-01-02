// SPDX-License-Identifier: Apache-2.0
// Private, little-endian emulator mailbox. No socket, device or HAL.
#ifndef L3_SIM_WIRE_H
#define L3_SIM_WIRE_H

#include "hn_link.h"
#include <string.h>

#if !defined(HN_L3_SIM_DRIVE) || __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "Only for the little-endian L3 controller simulator"
#endif

enum { L3_FRAME = 72, L3_GROUP = (1 + HN_LEGS) * L3_FRAME };
typedef struct {
    uint32_t op, now, a, b, c;
    uint8_t data[L3_GROUP];
} sim_input;

// Only these byte records cross the simulated CAN link. Like the passive
// reader, use a 32-bit standard ID, length, three zero bytes and IF-12.
static inline bool unpack_can(const uint8_t *p, hn_frame *f)
{
    if (p[1] > 7 || p[2] || p[3] || p[4] != HN_LEN || p[5] || p[6] || p[7]) return false;
    f->id = p[0] | ((uint16_t)p[1] << 8);
    f->len = HN_LEN;
    memcpy(f->data, p + 8, HN_LEN);
    return true;
}

static inline void pack_can(uint8_t *p, const hn_frame *f)
{
    memset(p, 0, 8);
    p[0] = f->id;
    p[1] = f->id >> 8;
    p[4] = f->len;
    memcpy(p + 8, f->data, HN_LEN);
}
#endif
