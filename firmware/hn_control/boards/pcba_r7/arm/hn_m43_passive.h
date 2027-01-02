// SPDX-License-Identifier: Apache-2.0
#ifndef HN_M43_PASSIVE_H
#define HN_M43_PASSIVE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// One serialized owner, four memory-only lanes. Every open invalidates all
// earlier lanes, including failed attempts. No TX, GPIO or HAL callback.
typedef struct {
    uint32_t config, pin_revision, host_boot, mcu_boot, generation, epoch;
    uint32_t baud, timer_hz, output_enables;
    uint8_t board, uart[4], rx_pin[4];
    bool simulation, listen_only, motor_output_isolated;
} hn_m43_binding;

typedef struct {
    uint64_t captured_us;
    int16_t q_mrad, dq_mrad_s, tau_mNm, temp_deci_c;
    uint16_t fault;
    uint8_t slot, mode;
} hn_m43_observation;

bool hn_m43_open(const hn_m43_binding *binding, uint64_t start_us);
// True means a decoded observation, including a nonzero motor fault.
// port, pin and epoch must be supplied by the capture, not the current lane.
bool hn_m43_dma(unsigned leg, uint32_t epoch, uint8_t port, uint8_t pin, bool error,
                const uint8_t *bytes, size_t length, uint64_t captured_us, uint64_t now_us,
                hn_m43_observation *out);

#ifdef __cplusplus
}
#endif
#endif
