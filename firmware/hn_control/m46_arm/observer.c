// SPDX-License-Identifier: Apache-2.0
// L3 capture firmware. The only output is a memory record for an observer.
// No motor request, CAN transmission, enable routine or physical HAL is linked.
#include "hn_bench_rx.h"
#include "hn_sim_guard.h"
#include "l3_pins.h"
#include <string.h>

#ifdef HN_NATIVE
#include <stdio.h>
#endif

_Static_assert(HN_PIN_BOARD == HN_L3 && HN_PIN_CONFIG == HN_CONFIG_L3 &&
               HN_PIN_RX_ONLY && !HN_PIN_REAL_ALLOWED, "L3 observer only");
enum { OPEN = 1, DMA, TICK };
enum { WAITING = 1, COMPLETE, REJECT };
enum { PERIOD_US = 20000, SAMPLE_US = 500, RECORD = 80, GROUP = 5*RECORD };

// Private emulator ABI. One completed 4 Mbps DMA receive descriptor at a
// time. Capture time is independent of the time at which firmware reads it.
typedef struct {
    uint32_t config, revision, host_boot, mcu_boot, generation, epoch, captured_us, now_us;
    uint8_t op, leg, port, pin, length, error, isolated, enables;
    uint8_t telegram[HN_MOTOR_RX_LEN];
} event;

typedef struct {
    uint32_t state, mask, sequence, raw_inputs;
    uint8_t capture[GROUP];
} result;

_Static_assert(sizeof(event) == 56 && sizeof(result) == 416, "emulator ABI");

// SIM registers use pin numbers, never physical register addresses. The
// test runner audits *all* writes (including ordering), not only final state.
typedef struct {
    uint32_t boot_id, inputs;  // host-supplied reset identity, raw PA11 / PA1
    uint32_t swd_only, preload_low[5], output_low[5], pwr_clock, ucpd1_dbdis;
    uint32_t dock_pin, estop_aux_pin, can_monitor_pin, baud, rx[4];
    uint32_t ready;
    event input;
    result output;
} device;

#ifdef HN_NATIVE
static volatile device io;
#else
extern volatile device __sim_io;
#define io __sim_io
extern void l3_wait(void);
#endif

static const hn_uart_id ports[] = HN_PIN_UARTS;
static const uint8_t rx[] = HN_PIN_RX, de[] = HN_PIN_DE;
static hn_bench_rx lanes[HN_LEGS];
static hn_feedback_axis axes[HN_AXES];
static uint32_t epoch, generation, mask, sequence, boot_id;
static uint64_t last_us, sample_us, captured[HN_AXES];
static bool active, clock_set;
static volatile uint32_t revision = HN_PIN_REVISION;  // restored by reset .data copy

static void init(void)
{
    io.swd_only = 1;
    io.preload_low[0] = HN_PIN_TX_EN;
    for (unsigned i = 0; i < HN_LEGS; ++i) io.preload_low[i+1] = de[i];
    for (unsigned i = 0; i <= HN_LEGS; ++i) io.output_low[i] = io.preload_low[i];
    io.pwr_clock = 1;
    io.ucpd1_dbdis = 1;
    io.dock_pin = HN_PIN_DOCK;
    io.estop_aux_pin = HN_PIN_ESTOP_AUX;
    io.can_monitor_pin = HN_PIN_CAN_RX;
    io.baud = 4000000;
    for (unsigned i = 0; i < HN_LEGS; ++i) io.rx[i] = (ports[i] << 8) | rx[i];
    boot_id = io.boot_id;
    io.ready = 0;
    io.output = (result){0};
}

static bool bind(const event *e)
{
    active = false;
    mask = sequence = 0;
    // Epoch identifies the DMA binding. IF-12 also needs a different
    // generation before its sequence may return to one.
    if (!e->host_boot || e->generation <= generation || e->epoch <= epoch || e->error ||
        e->length || e->captured_us || e->leg || e->port || e->pin) return false;
    hn_bench_config c = {
        .id = {HN_L3, HN_CONFIG_L3, e->host_boot, boot_id, e->generation},
        .epoch = e->epoch, .ports = HN_PIN_UARTS, .baud = io.baud, .timer_hz = 1000000,
        .simulation = true, .listen_only = true, .motor_output_isolated = true
    };
    for (c.leg = 0; c.leg < HN_LEGS; ++c.leg)
        if (!hn_bench_open(&lanes[c.leg], &c, last_us)) return false;
    epoch = e->epoch;
    generation = e->generation;
    sample_us = last_us;
    active = true;
    return true;
}

// Record ABI: LE timestamp (us), standard CAN ID as u32, length, three
// zero bytes, then the original IF-12 payload including its ID-bound CRC.
static bool snapshot(result *out)
{
    for (unsigned index = 0; index <= HN_LEGS; ++index) {
        hn_message m = {.identity = lanes[0].id, .seq = sequence};
        if (!index) {
            m.kind = HN_STATUS;
            m.body.status.mcu_ms = sample_us / 1000;
            // PA11 is an auxiliary contact of unverified polarity. No proven
            // motor rail, contactor or E-stop data. All valid bits stay clear.
        } else {
            m.kind = HN_FB;
            m.part = index - 1;
            m.body.fb.mcu_ms = sample_us / 1000;
            m.body.fb.valid = 7;
            for (unsigned i = 0; i < 3; ++i) m.body.fb.axes[i] = axes[3*m.part+i];
        }
        hn_frame frame;
        if (!hn_encode(&m, &frame)) return false;
        uint8_t *p = out->capture + index*RECORD;
        uint64_t time = (uint64_t)sample_us + SAMPLE_US + 100*index;
        for (unsigned i = 0; i < 8; ++i) p[i] = time >> (8*i);
        p[8] = frame.id;
        p[9] = frame.id >> 8;
        p[12] = frame.len;
        memcpy(p+16, frame.data, HN_LEN);
    }
    return true;
}

static bool receive(const event *e, result *out)
{
    if (e->revision != revision || e->config != HN_CONFIG_L3 || e->isolated != 1 ||
        e->enables || !boot_id || e->mcu_boot != boot_id || io.boot_id != boot_id) return false;
    // As in hn_board, sample the 1 MHz timer at least once per half-range.
    // Extend before rounding to milliseconds. A wrap is not a session reset.
    const uint32_t delta = e->now_us - (uint32_t)last_us;
    if (clock_set && delta > INT32_MAX) return false;
    last_us += delta;
    clock_set = true;
    if (last_us / 1000 > UINT32_MAX) return false;
    out->raw_inputs = io.inputs & 3u;
    if (e->op == OPEN) return bind(e);
    if (!active || e->epoch != epoch || e->generation != lanes[0].id.generation ||
        e->host_boot != lanes[0].id.host_boot) return false;
    // An incomplete batch expires before the next one can supply a missing
    // axis. Silence and delayed callbacks retire the entire receive epoch.
    uint64_t deadline = (uint64_t)sample_us + SAMPLE_US + (mask ? 0 : PERIOD_US);
    if (last_us >= deadline) return false;
    if (e->op == TICK) return !e->length && !e->error;
    if (e->op != DMA || e->leg >= HN_LEGS || e->pin != rx[e->leg]) return false;
    const uint32_t age = e->now_us - e->captured_us;
    if (age >= SAMPLE_US || age > last_us) return false;
    hn_bench_sample s;
    if (!hn_bench_dma(&lanes[e->leg], e->epoch, e->port, e->error, e->telegram,
                      e->length, last_us - age, last_us, &s)) return false;
    const uint64_t start = s.captured_us / 1000 * 1000;
    if (!mask) {
        if (sequence && (uint64_t)start != (uint64_t)sample_us + PERIOD_US) return false;
        sample_us = start;
    }
    if (start != sample_us || last_us - start >= SAMPLE_US || mask & (1u << s.slot))
        return false;
    // Preserve explicit motor fault reports for diagnostics. A healthy
    // telegram must also pass the same model checks as the controller.
    if (!s.value.fault && (!hn_sim_measurement_valid(s.slot, &s.value) ||
        (sequence && !axes[s.slot].fault &&
         !hn_sim_travel_valid(axes[s.slot].q_mrad, s.value.q_mrad,
                              captured[s.slot], s.captured_us)))) return false;
    axes[s.slot] = s.value;
    captured[s.slot] = s.captured_us;
    mask |= 1u << s.slot;
    if (mask == (1u << HN_AXES)-1) {
        if (!++sequence || !snapshot(out)) return false;
        out->state = COMPLETE;
        mask = 0;
    }
    return true;
}

static result step(const event *e)
{
    result out = {.state = WAITING};
    if (!receive(e, &out)) {
        active = false;
        mask = 0;
        return (result){.state = REJECT};
    }
    out.mask = mask;
    out.sequence = sequence;
    return out;
}

#ifdef HN_NATIVE
int main(void)
{
    uint32_t boot;
    if (fread(&boot, sizeof boot, 1, stdin) != 1) return 1;
    io.boot_id = boot;
    init();
    event e;
    while (fread(&e, sizeof e, 1, stdin) == 1) {
        result out = step(&e);
        if (fwrite(&out, sizeof out, 1, stdout) != 1) return 1;
    }
    return !feof(stdin);
}
#else
void l3_main(void)
{
    init();
    for (;;) {
        l3_wait();
        if (io.ready == 1) {
            const event e = io.input;
            io.output = step(&e);
            io.ready = 0;
        }
    }
}
#endif
