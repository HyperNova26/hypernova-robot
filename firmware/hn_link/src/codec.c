/* SPDX-License-Identifier: Apache-2.0 */
/* Copyright 2026 HYPERNOVA contributors. */
#include "hn_link.h"

enum { AXIS_BYTES = 10, AXES_PER_LEG = 3, FIRST_AXIS = 30, CRC_OFFSET = 62 };
_Static_assert(HN_LEN == CRC_OFFSET + 2, "IF-12 frame length");
_Static_assert(HN_AXES == HN_LEGS * AXES_PER_LEG, "IF-12 axis count");

static void put_u16(uint8_t *p, uint16_t value)
{
    p[0] = (uint8_t)value;
    p[1] = (uint8_t)(value >> 8);
}

static void put_u32(uint8_t *p, uint32_t value)
{
    put_u16(p, (uint16_t)value);
    put_u16(p + 2, (uint16_t)(value >> 16));
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static int16_t get_i16(const uint8_t *p)
{
    /* Avoid an implementation-defined unsigned-to-signed conversion. */
    const int32_t value = get_u16(p);
    return (int16_t)(value > INT16_MAX ? value - 65536 : value);
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)get_u16(p) | ((uint32_t)get_u16(p + 2) << 16);
}

static uint16_t crc_update(uint16_t crc, const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned bit = 0; bit < 8; ++bit) {
            const uint16_t poly = (crc & 0x8000u) ? 0x1021u : 0u;
            crc = (uint16_t)(((uint32_t)crc << 1) ^ poly);
        }
    }
    return crc;
}

uint16_t hn_crc16(const uint8_t *bytes, uint32_t length)
{
    return crc_update(0xffffu, bytes, length);
}

static uint16_t frame_crc(const hn_frame *frame)
{
    uint8_t id[2];
    put_u16(id, frame->id);
    return crc_update(hn_crc16(id, 2), frame->data, CRC_OFFSET);
}

static void put_target(uint8_t *p, const hn_target *axis)
{
    put_u16(p, (uint16_t)axis->q_mrad);
    put_u16(p + 2, (uint16_t)axis->dq_mrad_s);
    put_u16(p + 4, (uint16_t)axis->tau_mNm);
    put_u16(p + 6, axis->kp_centi);
    put_u16(p + 8, axis->kd_milli);
}

uint16_t hn_group_crc(const hn_target axes[HN_AXES])
{
    /* Leg order, independent of fragment arrival order, deadline and C padding. */
    uint8_t bytes[AXIS_BYTES];
    uint16_t crc = 0xffffu;
    for (unsigned i = 0; i < HN_AXES; ++i) {
        put_target(bytes, &axes[i]);
        crc = crc_update(crc, bytes, AXIS_BYTES);
    }
    return crc;
}

/* Both directions require the same identity, kind, part, mode and payload ranges. */
static bool message_id(const hn_message *m, uint16_t *id)
{
    const hn_identity *key = &m->identity;
    if (!key->host_boot || !key->mcu_boot || !key->generation || !m->seq)
        return false;
#ifdef HN_L3_OBSERVER
    if (key->board != HN_L3 || key->config != HN_CONFIG_L3 ||
        (m->kind != HN_STATUS && m->kind != HN_FB)) return false;
#elif defined(HN_L3_SIM_DRIVE)
    if (key->board != HN_L3_SIM || key->config != HN_CONFIG_L3_SIM) return false;
#else
    if ((key->board != HN_PCBA && key->board != HN_R7) || !key->config) return false;
#endif
    if (m->part >= HN_LEGS || (m->part && m->kind != HN_CMD && m->kind != HN_FB))
        return false;
    if (m->mode != (m->kind == HN_CMD ? HN_ACTIVE : 0))
        return false;

    switch (m->kind) {
    case HN_STOP:
        *id = 0x080;
        return true;
    case HN_HANDOVER:
        *id = HN_HANDOVER_ID;
        return true;
    case HN_HOST_HB:
        *id = 0x100;
        return true;
    case HN_STATUS:
        *id = 0x110;
        return m->body.status.valid <= 63 && m->body.status.flags <= 15 &&
               m->body.status.battery_permille <= 1000;
    case HN_CMD:
        *id = (uint16_t)(0x120 + m->part);
        return m->body.cmd.deadline_ms != 0;
    case HN_FB:
        *id = (uint16_t)(0x130 + m->part);
        return m->body.fb.valid <= 7;
    case HN_IMU:
        *id = 0x140;
        return m->body.imu.valid <= 1;
    default:
        return false;
    }
}

bool hn_encode(const hn_message *m, hn_frame *frame)
{
    if (!frame) return false;
    *frame = (hn_frame){0};
    uint16_t id;
    if (!m || !message_id(m, &id)) return false;

    frame->id = id;
    frame->len = HN_LEN;
    uint8_t *p = frame->data;
    p[0] = HN_VERSION;
    p[1] = m->kind;
    p[2] = m->identity.board;
    p[3] = HN_UNITS;
    put_u32(p + 4, m->identity.config);
    put_u32(p + 8, m->identity.host_boot);
    put_u32(p + 12, m->identity.mcu_boot);
    put_u32(p + 16, m->identity.generation);
    put_u32(p + 20, m->seq);
    p[24] = m->part;
    p[25] = m->mode;

    switch (m->kind) {
    case HN_CMD:
        put_u32(p + 26, m->body.cmd.deadline_ms);
        for (unsigned i = 0; i < AXES_PER_LEG; ++i)
            put_target(p + FIRST_AXIS + AXIS_BYTES * i, &m->body.cmd.axes[i]);
        put_u16(p + 60, m->body.cmd.group_crc);
        break;
    case HN_FB:
        put_u32(p + 26, m->body.fb.mcu_ms);
        for (unsigned i = 0; i < AXES_PER_LEG; ++i) {
            uint8_t *a = p + FIRST_AXIS + AXIS_BYTES * i;
            const hn_feedback_axis *axis = &m->body.fb.axes[i];
            put_u16(a, (uint16_t)axis->q_mrad);
            put_u16(a + 2, (uint16_t)axis->dq_mrad_s);
            put_u16(a + 4, (uint16_t)axis->tau_mNm);
            put_u16(a + 6, (uint16_t)axis->temp_deci_c);
            put_u16(a + 8, axis->fault);
        }
        p[60] = m->body.fb.valid;
        break;
    case HN_STATUS: {
        const hn_status *s = &m->body.status;
        put_u32(p + 26, s->mcu_ms);
        put_u32(p + 30, s->accepted);
        put_u32(p + 34, s->applied);
        put_u16(p + 38, s->valid);
        put_u16(p + 40, s->flags);
        put_u16(p + 42, s->bus_mv);
        put_u16(p + 44, s->battery_permille);
        put_u32(p + 46, s->fault_bits);
        p[50] = s->rejection;
        break;
    }
    case HN_IMU:
        put_u32(p + 26, m->body.imu.mcu_ms);
        for (unsigned i = 0; i < 6; ++i)
            put_u16(p + 30 + 2 * i, (uint16_t)m->body.imu.values[i]);
        p[42] = m->body.imu.valid;
        break;
    default: /* STOP, HANDOVER and HOST_HB have no payload. */
        break;
    }
    put_u16(p + CRC_OFFSET, frame_crc(frame));
    return true;
}

bool hn_decode(const hn_frame *frame, hn_message *message)
{
    if (!message) return false;
    *message = (hn_message){0};
    if (!frame || frame->len != HN_LEN) return false;
    const uint8_t *p = frame->data;
    if (p[0] != HN_VERSION || p[3] != HN_UNITS ||
        get_u16(p + CRC_OFFSET) != frame_crc(frame))
        return false;

    hn_message m = {0};
    m.kind = p[1];
    m.identity.board = p[2];
    m.identity.config = get_u32(p + 4);
    m.identity.host_boot = get_u32(p + 8);
    m.identity.mcu_boot = get_u32(p + 12);
    m.identity.generation = get_u32(p + 16);
    m.seq = get_u32(p + 20);
    m.part = p[24];
    m.mode = p[25];

    unsigned spare = 26;
    switch (m.kind) {
    case HN_CMD:
        m.body.cmd.deadline_ms = get_u32(p + 26);
        for (unsigned i = 0; i < AXES_PER_LEG; ++i) {
            const uint8_t *a = p + FIRST_AXIS + AXIS_BYTES * i;
            hn_target *axis = &m.body.cmd.axes[i];
            axis->q_mrad = get_i16(a);
            axis->dq_mrad_s = get_i16(a + 2);
            axis->tau_mNm = get_i16(a + 4);
            axis->kp_centi = get_u16(a + 6);
            axis->kd_milli = get_u16(a + 8);
        }
        m.body.cmd.group_crc = get_u16(p + 60);
        spare = CRC_OFFSET;
        break;
    case HN_FB:
        m.body.fb.mcu_ms = get_u32(p + 26);
        for (unsigned i = 0; i < AXES_PER_LEG; ++i) {
            const uint8_t *a = p + FIRST_AXIS + AXIS_BYTES * i;
            hn_feedback_axis *axis = &m.body.fb.axes[i];
            axis->q_mrad = get_i16(a);
            axis->dq_mrad_s = get_i16(a + 2);
            axis->tau_mNm = get_i16(a + 4);
            axis->temp_deci_c = get_i16(a + 6);
            axis->fault = get_u16(a + 8);
        }
        m.body.fb.valid = p[60];
        spare = 61;
        break;
    case HN_STATUS: {
        hn_status *s = &m.body.status;
        s->mcu_ms = get_u32(p + 26);
        s->accepted = get_u32(p + 30);
        s->applied = get_u32(p + 34);
        s->valid = get_u16(p + 38);
        s->flags = get_u16(p + 40);
        s->bus_mv = get_u16(p + 42);
        s->battery_permille = get_u16(p + 44);
        s->fault_bits = get_u32(p + 46);
        s->rejection = p[50];
        spare = 51;
        break;
    }
    case HN_IMU:
        m.body.imu.mcu_ms = get_u32(p + 26);
        for (unsigned i = 0; i < 6; ++i)
            m.body.imu.values[i] = get_i16(p + 30 + 2 * i);
        m.body.imu.valid = p[42];
        spare = 43;
        break;
    default:
        break;
    }

    uint16_t id;
    if (!message_id(&m, &id) || frame->id != id) return false;
    for (unsigned i = spare; i < CRC_OFFSET; ++i)
        if (p[i] != 0) return false;
    *message = m;
    return true;
}
