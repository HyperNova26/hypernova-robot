// SPDX-License-Identifier: Apache-2.0
#ifndef HN_BENCH_RX_H
#define HN_BENCH_RX_H

#include "hn_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

// SIM input binding only. No hardware registers, TX queue, DE or power callback.
// A passive GO capture has no command sequence or proof of brake completion.
typedef struct {
    hn_identity id;
    hn_uart_id ports[HN_LEGS];
    uint32_t baud, timer_hz, epoch;
    unsigned leg;
    bool simulation, listen_only, motor_output_isolated;
    uint32_t output_enables;  // Any requested output invalidates the profile.
} hn_bench_config;

typedef struct {
    hn_identity id;
    hn_uart_id port;
    uint32_t epoch;
    unsigned leg;
    uint64_t started_us, last_us, last_capture_us;
    bool active;
} hn_bench_rx;

typedef struct {
    hn_feedback_axis value;
    uint64_t captured_us;
    uint8_t slot, mode;
} hn_bench_sample;

bool hn_bench_open(hn_bench_rx *rx, const hn_bench_config *config, uint64_t started_us);
// One complete, already captured RX DMA descriptor from the selected leg.
// Epoch is capture metadata. Never infer it from the current service session.
bool hn_bench_dma(hn_bench_rx *rx, uint32_t epoch, hn_uart_id port, bool error,
                  const uint8_t *bytes, size_t length, uint64_t captured_us, uint64_t now_us,
                  hn_bench_sample *sample);

#ifdef __cplusplus
}
#endif
#endif
