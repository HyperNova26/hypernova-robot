// SPDX-License-Identifier: Apache-2.0
#include "hn_bench_rx.h"

bool hn_bench_open(hn_bench_rx *rx, const hn_bench_config *c, uint64_t started_us)
{
    if (!rx) return false;
    *rx = (hn_bench_rx){0};
    if (!c || !c->simulation || !c->listen_only || !c->motor_output_isolated || c->output_enables ||
        !c->epoch || !c->id.host_boot || !c->id.mcu_boot || !c->id.generation || c->leg >= HN_LEGS ||
        c->baud != 4000000 || c->timer_hz != 1000000) return false;
    for (unsigned i = 0; i < HN_LEGS; ++i)
        if (c->ports[i] == HN_UART_NONE || hn_uart_route(c->id, i) != c->ports[i]) return false;
    *rx = (hn_bench_rx){.id = c->id, .port = c->ports[c->leg], .leg = c->leg, .epoch = c->epoch,
                        .started_us = started_us, .last_us = started_us, .active = true};
    return true;
}

bool hn_bench_dma(hn_bench_rx *rx, uint32_t epoch, hn_uart_id port, bool error,
                  const uint8_t *bytes, size_t length, uint64_t captured_us, uint64_t now_us,
                  hn_bench_sample *sample)
{
    if (!sample) return false;
    *sample = (hn_bench_sample){0};
    if (!rx || !rx->active || epoch != rx->epoch || port != rx->port) return false;
    if (now_us < rx->last_us || error) {
        rx->active = false;
        return false;
    }
    rx->last_us = now_us;
    if (!bytes || length != HN_MOTOR_RX_LEN || captured_us <= rx->started_us ||
        captured_us <= rx->last_capture_us || captured_us > now_us ||
        now_us - captured_us >= 120000) return false;
    rx->last_capture_us = captured_us;
    const unsigned id = bytes[2] & 15u;
    if (id >= 3) return false;
    const unsigned slot = 3 * rx->leg + id;
    const hn_axis_mapping *axis = hn_lookup_axis(rx->id.board, rx->id.config, slot);
    const uint8_t mode = bytes[2] >> 4;
    hn_feedback_axis value;
    const hn_motor_result result = hn_motor_decode(axis, mode, bytes, length, &value);
    if (result != HN_MOTOR_OK && result != HN_MOTOR_FAULT) return false;
    *sample = (hn_bench_sample){.value = value, .captured_us = captured_us, .slot = slot, .mode = mode};
    return true;
}
