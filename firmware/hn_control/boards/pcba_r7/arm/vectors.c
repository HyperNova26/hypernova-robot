// SPDX-License-Identifier: Apache-2.0
#include "hn_m43_passive.h"
#include "profile.h"
#ifdef HN_NATIVE
#include <stdio.h>
#endif

// Exact integer capture output, independent of host padding and enum widths.
uint32_t hn_m43_results[8 + 2*12*4];
#define REQUIRE(test) do { if (!(test)) return __LINE__; } while (0)
#define DENY(test) do { REQUIRE(!(test)); ++hn_m43_results[6]; } while (0)

static void frame(uint8_t data[16], unsigned id, unsigned error)
{
    data[2] = (uint8_t)(0x10u + id);
    data[12] = (uint8_t)error;
    uint16_t crc = 0;
    for (unsigned i = 0; i < 14; ++i) {
        crc ^= data[i];
        for (unsigned j = 0; j < 8; ++j)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0x8408u : 0u);
    }
    data[14] = (uint8_t)crc;
    data[15] = (uint8_t)(crc >> 8);
}

int hn_m43_vectors(void)
{
    hn_m43_binding b = {
        .board = HN_PIN_BOARD, .config = HN_PIN_CONFIG, .pin_revision = HN_PIN_REVISION,
        .host_boot = 123, .mcu_boot = 456, .generation = 1, .epoch = 7,
        .baud = 4000000, .timer_hz = 1000000, .uart = HN_PIN_UARTS, .rx_pin = HN_PIN_RX,
        .simulation = true, .listen_only = true, .motor_output_isolated = true
    };
    hn_m43_results[0] = b.board;
    hn_m43_results[1] = b.config;
    hn_m43_results[2] = b.pin_revision;
    hn_m43_observation out;
    uint8_t data[16] = {0xfd, 0xee, 0, 0, 1, 0x40, 0, 0, 0x20, 0, 0, 30};
    frame(data, 0, 0);
    REQUIRE(hn_m43_open(&b, 100));
    for (unsigned phase = 0; phase < 2; ++phase) {
        for (unsigned slot = 0; slot < 12; ++slot) {
            const unsigned leg = slot/3, error = phase ? slot%4 + 1 : 0;
            frame(data, slot%3, error);
            const uint64_t t = 200 + 20*phase + slot;
            REQUIRE(hn_m43_dma(leg, b.epoch, b.uart[leg], b.rx_pin[leg], false, data, 16, t, t+1, &out));
            REQUIRE(out.slot == slot && out.captured_us == t && out.mode == 1 &&
                    out.fault == error && out.temp_deci_c == 300 && out.q_mrad && out.dq_mrad_s &&
                    out.tau_mNm == (leg%2 ? -6330 : 6330));
            ++hn_m43_results[3+phase];
            unsigned k = 8 + (12*phase+slot)*4;
            hn_m43_results[k] = out.slot | ((uint32_t)out.fault << 8);
            hn_m43_results[k+1] = (uint32_t)out.q_mrad;
            hn_m43_results[k+2] = (uint32_t)out.dq_mrad_s;
            hn_m43_results[k+3] = (uint32_t)out.tau_mNm;
        }
    }
    for (unsigned i = 0; i < 4; ++i) {
        frame(data, 0, 0);
        uint8_t port = b.uart[i], pin = b.rx_pin[i];
        hn_m43_results[5] |= (uint32_t)pin << (i*8);
        hn_m43_results[7] |= (uint32_t)port << (i*8);
        DENY(hn_m43_dma(i, 6, port, pin, false, data, 16, 500, 500, &out));
        REQUIRE(out.captured_us == 0 && out.fault == 0 && out.q_mrad == 0);
        DENY(hn_m43_dma(i, 7, b.uart[(i+1)%4], pin, false, data, 16, 500, 500, &out));
        DENY(hn_m43_dma(i, 7, port, b.rx_pin[(i+1)%4], false, data, 16, 500, 500, &out));
        DENY(hn_m43_dma(i, 7, port, pin, false, data, 15, 500, 500, &out));
        data[15] ^= 1;
        DENY(hn_m43_dma(i, 7, port, pin, false, data, 16, 500, 500, &out));
        data[15] ^= 1;
        DENY(hn_m43_dma(i, 7, port, pin, false, data, 16, 500, 501, &out));
        REQUIRE(hn_m43_dma(i, 7, port, pin, false, data, 16, 501, 120500, &out));
        DENY(hn_m43_dma(i, 7, port, pin, false, data, 16, 502, 120502, &out));
        DENY(hn_m43_dma(i, 7, port, pin, true, data, 16, 120503, 120503, &out));
        DENY(hn_m43_dma(i, 7, port, pin, false, data, 16, 120504, 120504, &out));
    }
    DENY(hn_m43_open(&b, 100));  // Do not reuse a prior capture epoch.
    hn_m43_binding bad;
#define REJECT_BINDING(field, value) do { \
    ++b.epoch; bad = b; ++bad.epoch; bad.field = (value); \
    REQUIRE(hn_m43_open(&b, 100)); \
    DENY(hn_m43_open(&bad, 100)); \
    DENY(hn_m43_dma(0, b.epoch, b.uart[0], b.rx_pin[0], false, data, 16, 500, 500, &out)); \
} while (0)
    REJECT_BINDING(board, 0);
    REJECT_BINDING(board, b.board == HN_PCBA ? HN_R7 : HN_PCBA);
    REJECT_BINDING(config, b.config ^ 1u);
    REJECT_BINDING(pin_revision, b.pin_revision ^ 1u);
    REJECT_BINDING(uart[0], b.uart[1]);
    REJECT_BINDING(rx_pin[3], HN_PIN_UNKNOWN);
    REJECT_BINDING(simulation, false);
    REJECT_BINDING(listen_only, false);
    REJECT_BINDING(motor_output_isolated, false);
    REJECT_BINDING(output_enables, 1);
    REJECT_BINDING(baud, 115200);
    REJECT_BINDING(timer_hz, 1000);
    REJECT_BINDING(epoch, 0);
    return 0;
}

#ifdef HN_NATIVE
int main(void)
{
    const int status = hn_m43_vectors();
    if (status) fprintf(stderr, "vector failed at line %d\n", status);
    if (status || fwrite(hn_m43_results, sizeof hn_m43_results, 1, stdout) != 1) return 1;
    return 0;
}
#endif
