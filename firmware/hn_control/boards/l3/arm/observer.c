// SPDX-License-Identifier: Apache-2.0
// L3 capture firmware. The only output is a memory record for an observer.
// No motor request, CAN transmission, enable routine or physical HAL is linked.
#include "hn_l3_feedback.h"
#include "l3_pins.h"

#ifdef HN_NATIVE
#include <stdio.h>
#endif

_Static_assert(HN_PIN_BOARD == HN_L3 && HN_PIN_CONFIG == HN_CONFIG_L3 &&
               HN_PIN_RX_ONLY && !HN_PIN_REAL_ALLOWED, "L3 observer only");
_Static_assert(sizeof(hn_l3_event) == 56 && sizeof(hn_l3_result) == 416, "emulator ABI");

// SIM registers use pin numbers, never physical register addresses. The
// test runner audits *all* writes (including ordering), not only final state.
typedef struct {
    uint32_t boot_id, inputs;  // host-supplied reset identity, raw PA11 / PA1
    uint32_t swd_only, preload_low[5], output_low[5], pwr_clock, ucpd1_dbdis;
    uint32_t dock_pin, estop_aux_pin, can_monitor_pin, baud, rx[4];
    uint32_t ready;
    hn_l3_event input;
    hn_l3_result output;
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
static hn_l3_feedback receiver;
static uint32_t boot_id;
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
    io.output = (hn_l3_result){0};
}

static hn_l3_result step(const hn_l3_event *e)
{
    hn_l3_result out;
    const bool valid = io.boot_id == boot_id && io.baud == 4000000 && revision == HN_PIN_REVISION;
    hn_l3_feedback_step(&receiver, e, valid ? boot_id : 0, io.inputs, &out);
    return out;
}

#ifdef HN_NATIVE
int main(void)
{
    uint32_t boot;
    if (fread(&boot, sizeof boot, 1, stdin) != 1) return 1;
    io.boot_id = boot;
    init();
    hn_l3_event e;
    while (fread(&e, sizeof e, 1, stdin) == 1) {
        hn_l3_result out = step(&e);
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
            const hn_l3_event e = io.input;
            io.output = step(&e);
            io.ready = 0;
        }
    }
}
#endif
