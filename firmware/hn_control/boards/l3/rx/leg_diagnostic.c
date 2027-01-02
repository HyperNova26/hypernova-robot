// SPDX-License-Identifier: Apache-2.0
#include "leg_diagnostic.h"
#include "hn_sim_guard.h"
#include "l3_pins.h"
#include <string.h>

_Static_assert(HN_AXES == HN_LEG_AXES * HN_LEGS && sizeof(hn_leg_result) == 48, "leg diagnostic ABI");

static uint32_t leg_mask(unsigned leg)
{
    return ((1u << HN_LEG_AXES) - 1u) << (HN_LEG_AXES * leg);
}

static bool open_lane(hn_leg_receiver *r, const hn_l3_event *e, unsigned leg)
{
    const hn_bench_config c = {
        .id = {HN_L3, HN_CONFIG_L3, e->host_boot, e->mcu_boot, e->generation},
        .epoch = e->epoch, .ports = HN_PIN_UARTS, .leg = leg,
        .baud = 4000000, .timer_hz = 1000000, .simulation = true,
        .listen_only = true, .motor_output_isolated = true
    };
    if (r->lane.active || e->length || !hn_bench_open(&r->lane, &c, e->now_us)) return false;
    r->active = true;
    r->first_us = r->now_us = e->now_us;
    return true;
}

static bool collect_axis(hn_leg_receiver *r, const hn_bench_sample *s, hn_leg_result *out)
{
    // The mask uses global slots. Only the selected leg has local storage.
    const unsigned axis = s->slot % HN_LEG_AXES;
    const uint32_t bit = 1u << s->slot;
    if (r->mask & bit) return false;
    if (!s->value.fault && (!hn_sim_measurement_valid(s->slot, &s->value) ||
        (r->sequence && !r->axes[axis].fault &&
         !hn_sim_travel_valid(r->axes[axis].q_mrad, s->value.q_mrad,
                              r->captures[axis], s->captured_us)))) return false;
    r->axes[axis] = s->value;
    r->captures[axis] = s->captured_us;
    r->mask |= bit;
    if (r->mask != leg_mask(r->lane.leg)) return true;
    if (!++r->sequence) return false;
    memcpy(out->axes, r->axes, sizeof r->axes);
    out->state = HN_L3_COMPLETE;
    out->mask = r->mask;
    r->mask = 0;
    return true;
}

static bool observe(hn_leg_receiver *r, const hn_l3_event *e, unsigned leg, hn_leg_result *out)
{
    static const uint8_t pins[] = HN_PIN_RX;
    if (leg >= HN_LEGS || e->revision != HN_PIN_REVISION || e->config != HN_CONFIG_L3 ||
        e->isolated != 1 || e->enables || e->error) return false;
    if (e->op == HN_L3_OPEN) return open_lane(r, e, leg);
    if (!r->active || leg != r->lane.leg || e->epoch != r->lane.epoch ||
        e->generation != r->lane.id.generation || e->host_boot != r->lane.id.host_boot ||
        e->mcu_boot != r->lane.id.mcu_boot) return false;
    const uint32_t delta = e->now_us - (uint32_t)r->now_us;
    if (delta > INT32_MAX) return false;
    r->now_us += delta;
    // Start the assembly window at the first observed frame. The passive
    // source and the MCU timer need not share a millisecond boundary.
    const uint64_t elapsed = r->now_us - r->first_us;
    if (elapsed >= HN_L3_SAMPLE_US + (r->mask ? 0 : HN_L3_PERIOD_US)) return false;
    if (e->op == HN_L3_TICK) return !e->length;
    if (e->op != HN_L3_DMA || e->leg != leg || e->pin != pins[leg] ||
        e->captured_us != e->now_us) return false;
    hn_bench_sample s;
    if (!hn_bench_dma(&r->lane, e->epoch, e->port, e->error, e->telegram, e->length,
                      r->now_us, r->now_us, &s)) return false;
    if (!r->mask) {
        if (r->sequence && elapsed < HN_L3_PERIOD_US - HN_L3_SAMPLE_US) return false;
        r->first_us = r->now_us;
    }
    return collect_axis(r, &s, out);
}

void hn_leg_step(hn_leg_receiver *r, const hn_l3_event *e, uint32_t boot_id,
                 uint32_t selector, uint32_t inputs, hn_leg_result *out)
{
    *out = (hn_leg_result){.state = HN_L3_WAITING};
    if (!boot_id || e->mcu_boot != boot_id || !observe(r, e, selector-1, out)) {
        r->active = false;
        r->mask = 0;
        *out = (hn_leg_result){.state = HN_L3_REJECT};
        return;
    }
    out->raw_inputs = inputs & 3u;
    if (out->state == HN_L3_WAITING) out->mask = r->mask;
    out->sequence = r->sequence;
}
