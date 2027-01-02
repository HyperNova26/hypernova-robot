// SPDX-License-Identifier: Apache-2.0
// Common L3 passive receiver. No HAL, motion requests or bus transmissions.
#include "hn_l3_feedback.h"
#include "hn_sim_guard.h"
#include "l3_pins.h"
#include <string.h>

_Static_assert(HN_PIN_BOARD == HN_L3 && HN_PIN_CONFIG == HN_CONFIG_L3 &&
               HN_PIN_RX_ONLY && !HN_PIN_REAL_ALLOWED, "L3 observer only");

static bool bind(hn_l3_feedback *rx, const hn_l3_event *e)
{
    // Epoch identifies the DMA binding. IF-12 also needs a different
    // generation before its sequence may return to one.
    if (!e->host_boot || e->generation <= rx->generation || e->epoch <= rx->epoch ||
        e->error || e->length || e->captured_us || e->leg || e->port || e->pin) return false;
    hn_bench_config c = {
        .id = {HN_L3, HN_CONFIG_L3, e->host_boot, e->mcu_boot, e->generation},
        .epoch = e->epoch, .ports = HN_PIN_UARTS, .baud = 4000000, .timer_hz = 1000000,
        .simulation = true, .listen_only = true, .motor_output_isolated = true
    };
    for (c.leg = 0; c.leg < HN_LEGS; ++c.leg)
        if (!hn_bench_open(&rx->lanes[c.leg], &c, rx->last_us)) return false;
    rx->epoch = e->epoch;
    rx->generation = e->generation;
    rx->sample_us = rx->last_us;
    rx->mask = rx->sequence = 0;
    rx->active = true;
    return true;
}

// Record ABI: LE timestamp (us), standard CAN ID as u32, length, three
// zero bytes, then the original IF-12 payload including its ID-bound CRC.
static bool snapshot(const hn_l3_feedback *rx, hn_l3_result *out)
{
    for (unsigned index = 0; index <= HN_LEGS; ++index) {
        hn_message m = {.identity = rx->lanes[0].id, .seq = rx->sequence};
        if (!index) {
            m.kind = HN_STATUS;
            m.body.status.mcu_ms = rx->sample_us / 1000;
            // The auxiliary pins prove no motor rail, contactor or E-stop
            // state. All status validity and permission bits stay clear.
        } else {
            m.kind = HN_FB;
            m.part = index - 1;
            m.body.fb.mcu_ms = rx->sample_us / 1000;
            m.body.fb.valid = 7;
            for (unsigned i = 0; i < 3; ++i) m.body.fb.axes[i] = rx->axes[3*m.part+i];
        }
        hn_frame frame;
        if (!hn_encode(&m, &frame)) return false;
        uint8_t *p = out->capture + index*HN_L3_RECORD_BYTES;
        uint64_t time = rx->sample_us + HN_L3_SAMPLE_US + 100*index;
        for (unsigned i = 0; i < 8; ++i) p[i] = time >> (8*i);
        p[8] = frame.id;
        p[9] = frame.id >> 8;
        p[12] = frame.len;
        memcpy(p+16, frame.data, HN_LEN);
    }
    return true;
}

static bool receive(hn_l3_feedback *rx, const hn_l3_event *e, uint32_t boot_id, hn_l3_result *out)
{
    static const uint8_t pins[] = HN_PIN_RX;
    if (e->revision != HN_PIN_REVISION || e->config != HN_CONFIG_L3 || e->isolated != 1 ||
        e->enables || !boot_id || e->mcu_boot != boot_id) return false;
    // As in hn_board, sample the 1 MHz timer at least once per half-range.
    // Extend before rounding to milliseconds. A wrap is not a session reset.
    const uint32_t delta = e->now_us - (uint32_t)rx->last_us;
    if (rx->clock_set && delta > INT32_MAX) return false;
    rx->last_us += delta;
    rx->clock_set = true;
    if (rx->last_us / 1000 > UINT32_MAX) return false;
    if (e->op == HN_L3_OPEN) return bind(rx, e);
    if (!rx->active || e->epoch != rx->epoch || e->generation != rx->generation ||
        e->host_boot != rx->lanes[0].id.host_boot || boot_id != rx->lanes[0].id.mcu_boot) return false;
    // An incomplete batch expires before the next one can supply a missing
    // axis. Silence and delayed callbacks retire the entire receive epoch.
    uint64_t deadline = rx->sample_us + HN_L3_SAMPLE_US + (rx->mask ? 0 : HN_L3_PERIOD_US);
    if (rx->last_us >= deadline) return false;
    if (e->op == HN_L3_TICK) return !e->length && !e->error;
    if (e->op != HN_L3_DMA || e->leg >= HN_LEGS || e->pin != pins[e->leg]) return false;
    const uint32_t age = e->now_us - e->captured_us;
    if (age >= HN_L3_SAMPLE_US || age > rx->last_us) return false;
    hn_bench_sample s;
    if (!hn_bench_dma(&rx->lanes[e->leg], e->epoch, e->port, e->error, e->telegram,
                      e->length, rx->last_us - age, rx->last_us, &s)) return false;
    const uint64_t start = s.captured_us / 1000 * 1000;
    if (!rx->mask) {
        if (rx->sequence && start != rx->sample_us + HN_L3_PERIOD_US) return false;
        rx->sample_us = start;
    }
    if (start != rx->sample_us || rx->last_us - start >= HN_L3_SAMPLE_US ||
        rx->mask & (1u << s.slot)) return false;
    // Preserve motor faults for diagnostics. A healthy telegram must also
    // pass the same measurement and travel checks as the controller.
    if (!s.value.fault && (!hn_sim_measurement_valid(s.slot, &s.value) ||
        (rx->sequence && !rx->axes[s.slot].fault &&
         !hn_sim_travel_valid(rx->axes[s.slot].q_mrad, s.value.q_mrad,
                              rx->captured[s.slot], s.captured_us)))) return false;
    rx->axes[s.slot] = s.value;
    rx->captured[s.slot] = s.captured_us;
    rx->mask |= 1u << s.slot;
    if (rx->mask == (1u << HN_AXES)-1) {
        if (!++rx->sequence || !snapshot(rx, out)) return false;
        out->state = HN_L3_COMPLETE;
        rx->mask = 0;
    }
    return true;
}

void hn_l3_feedback_step(hn_l3_feedback *rx, const hn_l3_event *e, uint32_t boot_id,
                         uint32_t raw_inputs, hn_l3_result *out)
{
    if (out) *out = (hn_l3_result){.state = HN_L3_WAITING};
    if (!rx || !e || !out || !receive(rx, e, boot_id, out)) {
        if (rx) {
            rx->active = false;
            rx->mask = 0;
        }
        if (out) *out = (hn_l3_result){.state = HN_L3_REJECT};
        return;
    }
    out->raw_inputs = raw_inputs & 3u;
    out->mask = rx->mask;
    out->sequence = rx->sequence;
}
