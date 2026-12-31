// SPDX-License-Identifier: Apache-2.0
// Standalone M22 SIM adapter tests. No ROS, HAL or serial device.
#include "hn_motor.h"
#include "go_m8010.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); \
    exit(EXIT_FAILURE); \
} } while (0)

// FL/FR thigh fixture from test_mapping.cpp. Independently calculated counts
// (tau, dq, q) = +/-(128, -128, 6612), gains (798, 15), temperature 27 C.
static const hn_target thigh = {200, -500, 3165, 2500, 500};
static const uint8_t tx[2][17] = {
    {0xfe,0xee,0x11,0x80,0x00,0x80,0xff,0xd4,0x19,0x00,0x00,0x1e,0x03,0x0f,0x00,0x15,0xda},
    {0xfe,0xee,0x11,0x80,0xff,0x80,0x00,0x2c,0xe6,0xff,0xff,0x1e,0x03,0x0f,0x00,0x4b,0x5e}
};
static const uint8_t rx[2][16] = {
    {0xfd,0xee,0x11,0x80,0x00,0x80,0xff,0xd4,0x19,0x00,0x00,0x1b,0x00,0x00,0x00,0x90},
    {0xfd,0xee,0x11,0x80,0xff,0x80,0x00,0x2c,0xe6,0xff,0xff,0x1b,0x00,0x00,0x80,0xc6}
};

static void seal(uint8_t data[16])
{
    const uint16_t crc = go_m8010_crc(data, 14);
    data[14] = (uint8_t)crc;
    data[15] = (uint8_t)(crc >> 8);
}

static void vectors(uint8_t board, uint32_t config)
{
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        const hn_axis_mapping *a = hn_lookup_axis(board, config, 3 * leg + 1);
        uint8_t frame[17];
        hn_feedback_axis fb;
        CHECK(hn_motor_encode(a, HN_MOTOR_FOC, &thigh, frame) == HN_MOTOR_OK);
        CHECK(!memcmp(frame, tx[leg % 2], sizeof frame));
        CHECK(hn_motor_decode(a, HN_MOTOR_FOC, rx[leg % 2], 16, &fb) == HN_MOTOR_OK);
        CHECK(fb.q_mrad == 200 && fb.dq_mrad_s == -496 && fb.tau_mNm == 3165);
        CHECK(fb.temp_deci_c == 270 && fb.fault == 0);
    }
}

static void sweep(uint8_t board, uint32_t config)
{
    for (unsigned slot = 0; slot < HN_AXES; ++slot) {
        const hn_axis_mapping *a = hn_lookup_axis(board, config, slot);
        uint8_t frame[17], data[16] = {0xfd, 0xee};
        hn_feedback_axis fb;
        CHECK(hn_motor_encode(a, HN_MOTOR_BRAKE, NULL, frame) == HN_MOTOR_OK);
        CHECK(frame[2] == slot % 3 && !memcmp(frame + 3, (uint8_t[12]){0}, 12));
        data[2] = frame[2];
        seal(data);
        CHECK(hn_motor_decode(a, HN_MOTOR_BRAKE, data, 16, &fb) == HN_MOTOR_OK);

        // Exercise the converter independently of the 12-axis group guard.
        // Loop the resulting rotor counts back in a synthetic feedback frame.
        for (int i = -3000; i <= 3000; ++i) {
            const hn_target t = {(int16_t)i, (int16_t)(10 * i), (int16_t)(79 * i / 10),
                                 2500, 500};
            CHECK(hn_motor_encode(a, HN_MOTOR_FOC, &t, frame) == HN_MOTOR_OK);
            CHECK(frame[2] == 0x10 + slot % 3);
            memcpy(data + 2, frame + 2, 9);
            seal(data);
            CHECK(hn_motor_decode(a, HN_MOTOR_FOC, data, 16, &fb) == HN_MOTOR_OK);
            CHECK(fb.q_mrad == i);
            CHECK(abs(fb.dq_mrad_s - t.dq_mrad_s) <= 4);
            CHECK(abs(fb.tau_mNm - t.tau_mNm) <= 25);
        }
    }
}

static void invalid_request(const hn_axis_mapping *a)
{
    uint8_t frame[17];
    CHECK(hn_motor_encode(a, HN_MOTOR_FOC, &thigh, frame) == HN_MOTOR_OK);
    CHECK(hn_motor_encode(a, 2, &thigh, frame) == HN_MOTOR_MODE);
    CHECK(!memcmp(frame, (uint8_t[17]){0}, 17));
    CHECK(hn_motor_encode(a, HN_ACTIVE, &thigh, frame) == HN_MOTOR_MODE);
    CHECK(hn_motor_encode(a, HN_MOTOR_FOC, NULL, frame) == HN_MOTOR_INVALID);
    CHECK(hn_motor_encode(a, HN_MOTOR_BRAKE, &thigh, frame) == HN_MOTOR_INVALID);
    CHECK(hn_motor_encode(NULL, HN_MOTOR_FOC, &thigh, frame) == HN_MOTOR_INVALID);
    CHECK(hn_motor_encode(a, HN_MOTOR_FOC, &thigh, NULL) == HN_MOTOR_INVALID);
    hn_axis_mapping bad[] = {*a, *a, *a, *a, *a, *a};
    bad[0].motor_id = 15;
    bad[1].motor_id = 17;
    bad[2].direction = 0;
    bad[3].gear_centi = 0;
    bad[4].zero_mrad = INT32_MAX;
    bad[5].bus = NULL;
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        CHECK(hn_motor_encode(&bad[i], HN_MOTOR_FOC, &thigh, frame) == HN_MOTOR_INVALID);
    }
}

static void invalid_reply(const hn_axis_mapping *a)
{
    uint8_t data[16];
    hn_feedback_axis fb = {.fault = 99};
    CHECK(hn_motor_decode(a, 2, rx[0], 16, &fb) == HN_MOTOR_MODE);
    CHECK(hn_motor_decode(a, 1, rx[0], 15, &fb) == HN_MOTOR_LENGTH);
    CHECK(hn_motor_decode(a, 1, rx[0], 17, &fb) == HN_MOTOR_LENGTH);
    CHECK(hn_motor_decode(a, 1, NULL, 16, &fb) == HN_MOTOR_INVALID);
    CHECK(hn_motor_decode(a, 1, rx[0], 16, NULL) == HN_MOTOR_INVALID);
    for (unsigned bit = 0; bit < 128; ++bit) {
        memcpy(data, rx[0], 16);
        data[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        const hn_motor_result expected = bit < 16 ? HN_MOTOR_HEADER : HN_MOTOR_CRC;
        CHECK(hn_motor_decode(a, 1, data, 16, &fb) == expected);
    }
    static const struct { uint8_t offset, byte; hn_motor_result result; } changes[] = {
        {2, 0x10, HN_MOTOR_ID}, {2, 0x1f, HN_MOTOR_ID},
        {2, 0x21, HN_MOTOR_MODE}, {2, 0x01, HN_MOTOR_MODE},
        {2, 0x91, HN_MOTOR_HEADER}, {13, 0x80, HN_MOTOR_HEADER},
        {4, 0x7f, HN_MOTOR_RANGE}, {6, 0x80, HN_MOTOR_RANGE},
        {10, 0x7f, HN_MOTOR_RANGE}, {10, 0x80, HN_MOTOR_RANGE}
    };
    for (unsigned i = 0; i < sizeof changes / sizeof changes[0]; ++i) {
        memcpy(data, rx[0], 16);
        data[changes[i].offset] = changes[i].byte;
        seal(data);
        CHECK(hn_motor_decode(a, 1, data, 16, &fb) == changes[i].result);
    }
    CHECK(fb.fault == 99);
    for (unsigned err = 1; err <= 7; ++err) {
        memcpy(data, rx[0], 16);
        data[11] = 0xfb;  // -5 C
        data[12] = (uint8_t)(0xf8 | err);
        data[13] = 0x7f;  // maximum force field is not an error flag
        seal(data);
        CHECK(hn_motor_decode(a, 1, data, 16, &fb) == HN_MOTOR_FAULT);
        CHECK(fb.fault == err && fb.temp_deci_c == -50);
    }
}

int main(void)
{
    vectors(HN_PCBA, HN_CONFIG_PCBA);
    vectors(HN_R7, HN_CONFIG_R7);
    sweep(HN_PCBA, HN_CONFIG_PCBA);
    sweep(HN_R7, HN_CONFIG_R7);
    const hn_axis_mapping *a = hn_lookup_axis(HN_R7, HN_CONFIG_R7, 1);
    invalid_request(a);
    invalid_reply(a);
    puts("GO adapter passed: PCBA/R7, 144024 round trips, 128 single-bit errors, invalid frames and faults");
    return 0;
}
