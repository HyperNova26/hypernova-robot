// SPDX-License-Identifier: Apache-2.0
#include "hn_m43_passive.h"
#include "hn_bench_rx.h"
#include "profile.h"

_Static_assert(HN_PIN_SCHEMA == 1 && HN_PIN_REAL_ALLOWED == 0 && HN_PIN_RX_ONLY == 1,
               "expected an offline receiver profile");
_Static_assert(HN_LEGS == 4 && (HN_PIN_BOARD == HN_PCBA || HN_PIN_BOARD == HN_R7),
               "unsupported wiring");

static hn_bench_rx lanes[HN_LEGS];
static uint32_t last_epoch;
static const hn_uart_id ports[HN_LEGS] = HN_PIN_UARTS;
static const uint8_t pins[HN_LEGS] = HN_PIN_RX;

bool hn_m43_open(const hn_m43_binding *b, uint64_t start_us)
{
    for (unsigned i = 0; i < HN_LEGS; ++i) lanes[i].active = false;
    if (!b || b->epoch <= last_epoch || b->board != HN_PIN_BOARD || b->config != HN_PIN_CONFIG ||
        b->pin_revision != HN_PIN_REVISION) return false;
    hn_bench_config config = {
        .id = {b->board, b->config, b->host_boot, b->mcu_boot, b->generation},
        .baud = b->baud, .timer_hz = b->timer_hz, .epoch = b->epoch,
        .simulation = b->simulation, .listen_only = b->listen_only,
        .motor_output_isolated = b->motor_output_isolated, .output_enables = b->output_enables
    };
    for (unsigned i = 0; i < HN_LEGS; ++i) {
        if (pins[i] == HN_PIN_UNKNOWN || b->uart[i] != ports[i] || b->rx_pin[i] != pins[i]) return false;
        config.ports[i] = ports[i];
    }
    for (unsigned i = 0; i < HN_LEGS; ++i) {
        config.leg = i;
        if (!hn_bench_open(&lanes[i], &config, start_us)) {
            for (unsigned j = 0; j < i; ++j) lanes[j].active = false;
            return false;
        }
    }
    last_epoch = b->epoch;
    return true;
}

bool hn_m43_dma(unsigned leg, uint32_t epoch, uint8_t port, uint8_t pin, bool error,
                const uint8_t *bytes, size_t length, uint64_t captured_us, uint64_t now_us,
                hn_m43_observation *out)
{
    if (!out) return false;
    *out = (hn_m43_observation){0};
    if (leg >= HN_LEGS || pins[leg] != pin || ports[leg] != port) return false;
    hn_bench_sample sample;
    if (!hn_bench_dma(&lanes[leg], epoch, ports[leg], error, bytes, length,
                      captured_us, now_us, &sample)) return false;
    *out = (hn_m43_observation){
        .captured_us = sample.captured_us, .slot = sample.slot, .mode = sample.mode,
        .q_mrad = sample.value.q_mrad, .dq_mrad_s = sample.value.dq_mrad_s,
        .tau_mNm = sample.value.tau_mNm, .temp_deci_c = sample.value.temp_deci_c,
        .fault = sample.value.fault
    };
    return true;
}
