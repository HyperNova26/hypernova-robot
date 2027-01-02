// SPDX-License-Identifier: Apache-2.0
#include <stdint.h>
#include <stdio.h>

extern int hn_m28_vectors(void);
extern uint32_t hn_m28_results[16];

int main(void)
{
    const int error = hn_m28_vectors();
    if (error) {
        fprintf(stderr, "M28 vector failed at line %d\n", error);
        return 1;
    }
    for (unsigned i = 0; i < 16; ++i)
        for (unsigned j = 0; j < 4; ++j)
            if (putchar((int)((hn_m28_results[i] >> (8 * j)) & 255u)) == EOF) return 1;
    return fflush(stdout) != 0;
}
