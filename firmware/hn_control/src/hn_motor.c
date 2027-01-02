// SPDX-License-Identifier: Apache-2.0
#include "hn_motor.h"
#include "go_m8010.h"

_Static_assert(HN_MOTOR_TX_LEN == GO_M8010_TX_LEN && HN_MOTOR_RX_LEN == GO_M8010_RX_LEN,
               "unexpected GO frame size");
_Static_assert(HN_MOTOR_BRAKE == GO_M8010_MODE_BRAKE && HN_MOTOR_FOC == GO_M8010_MODE_FOC,
               "unexpected GO mode");

static bool valid_axis(const hn_axis_mapping *axis)
{
    // Only synthetic fixtures. Never allow a masked/broadcast ID.
    return axis && axis->bus && axis->bus[0] && axis->motor_id < HN_AXES / HN_LEGS &&
           (axis->direction == 1 || axis->direction == -1) &&
           axis->zero_mrad == axis->direction * (axis->motor_id + 1) && axis->gear_centi == 633;
}

static float ratio(const hn_axis_mapping *axis)
{
    return axis->direction * axis->gear_centi / 100.0f;
}

#ifndef HN_L3_OBSERVER
hn_motor_result hn_motor_encode(const hn_axis_mapping *axis, uint8_t mode,
                                const hn_target *target, uint8_t frame[HN_MOTOR_TX_LEN])
{
    if (!frame) return HN_MOTOR_INVALID;
    for (unsigned i = 0; i < HN_MOTOR_TX_LEN; ++i) frame[i] = 0;
    if (!valid_axis(axis)) return HN_MOTOR_INVALID;
    if (mode != HN_MOTOR_FOC && mode != HN_MOTOR_BRAKE) return HN_MOTOR_MODE;
    if ((mode == HN_MOTOR_FOC) != (target != NULL)) return HN_MOTOR_INVALID;

    go_m8010_cmd_t cmd = {.id = axis->motor_id, .mode = mode};
    if (target) {
        // Rotor zero is added after conversion. The ideal gear conserves
        // power; a PD gain sees both the torque and position scale factors.
        const float r = ratio(axis);
        cmd.q = ((float)axis->zero_mrad + r * target->q_mrad) / 1000.0f;
        cmd.dq = r * target->dq_mrad_s / 1000.0f;
        cmd.tau = target->tau_mNm / (1000.0f * r);
        cmd.kp = target->kp_centi / (100.0f * r * r);
        cmd.kd = target->kd_milli / (1000.0f * r * r);
        // Even at IF-12 type extrema the validated fixture gives |q|, |dq|
        // < 208, |tau| < 5.18 and gains < 16.36. No GO clamp is reachable.
    }
    go_m8010_encode(&cmd, frame);
    return HN_MOTOR_OK;
}
#endif

static bool round_i16(float value, int16_t *out)
{
    // Nearest, ties away from zero. Check the rounded range before casting.
    if (!(value > -32768.5f && value < 32767.5f)) return false;
    *out = (int16_t)(value < 0 ? value - 0.5f : value + 0.5f);
    return true;
}

hn_motor_result hn_motor_decode(const hn_axis_mapping *axis, uint8_t expected_mode,
                                const uint8_t *frame, size_t length, hn_feedback_axis *out)
{
    if (!valid_axis(axis) || !frame || !out) return HN_MOTOR_INVALID;
    if (expected_mode != HN_MOTOR_FOC && expected_mode != HN_MOTOR_BRAKE) return HN_MOTOR_MODE;
    if (length != HN_MOTOR_RX_LEN) return HN_MOTOR_LENGTH;
    if (frame[0] != 0xfd || frame[1] != 0xee) return HN_MOTOR_HEADER;
    go_m8010_fbk_t fb;
    if (!go_m8010_decode(frame, &fb)) return HN_MOTOR_CRC;
    // The original decoder masks reserved bits. Require the v1 layout.
    if ((frame[2] | frame[13]) & 0x80u) return HN_MOTOR_HEADER;
    if (fb.id != axis->motor_id) return HN_MOTOR_ID;
    if (fb.mode != expected_mode) return HN_MOTOR_MODE;

    const float r = ratio(axis);
    hn_feedback_axis result = {.temp_deci_c = (int16_t)(10 * fb.temp_c), .fault = fb.merror};
    if (!round_i16((fb.q * 1000.0f - (float)axis->zero_mrad) / r, &result.q_mrad) ||
        !round_i16(fb.dq * 1000.0f / r, &result.dq_mrad_s) ||
        !round_i16(fb.tau * 1000.0f * r, &result.tau_mNm)) return HN_MOTOR_RANGE;
    *out = result;
    return fb.merror ? HN_MOTOR_FAULT : HN_MOTOR_OK;
}
