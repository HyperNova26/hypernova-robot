// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdint.h>
#include <sys/types.h>

// One configured interface per process. This transport has no send operation.
int l3_open_rx(const char *interface);
// Returns one complete 72-byte CAN FD datagram plus its kernel queue age,
// an invalid size for malformed packets, or -1 with errno for an I/O error.
ssize_t l3_receive(int fd, uint8_t wire[72], uint64_t *age_us);
