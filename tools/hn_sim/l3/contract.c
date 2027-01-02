// SPDX-License-Identifier: Apache-2.0
// Compile separately in each namespace. No board or bus IO.
#include "hn_mapping.h"
#include <assert.h>

int main(void)
{
    const hn_identity l3 = {0x83, 0x4c330001, 123, 456, 1};
    hn_message m = {.identity = l3, .seq = 1, .kind = HN_STATUS}, decoded;
    hn_frame frame;
    const hn_identity sim = {0x84, 0x4c335301, 123, 456, 1};
#ifndef HN_L3_SIM_DRIVE
    hn_message other = {.identity = sim, .seq = 1, .kind = HN_STATUS};
    assert(!hn_board_config(sim.board) && !hn_encode(&other, &frame));
#endif
#ifdef HN_L3_OBSERVER
    assert(hn_board_config(HN_L3) == HN_CONFIG_L3 && hn_lookup_axis(HN_L3, HN_CONFIG_L3, 11));
    assert(hn_board_config(HN_R7) == 0 && hn_board_config(HN_PCBA) == 0);
    assert(hn_encode(&m, &frame) && hn_decode(&frame, &decoded));
    for (unsigned i = 0; i < HN_LEGS; ++i) {
        m.kind = HN_FB;
        m.part = i;
        assert(hn_encode(&m, &frame) && hn_decode(&frame, &decoded));
    }
    m.part = 0;
    m.identity.config = HN_CONFIG_R7;
    assert(!hn_encode(&m, &frame));
    m.identity = l3;
    m.kind = HN_STATUS;
    m.identity.board = HN_R7;
    m.identity.config = HN_CONFIG_R7;
    assert(!hn_encode(&m, &frame));
#elif defined(HN_L3_SIM_DRIVE)
    assert(!hn_board_config(l3.board) && !hn_encode(&m, &frame));
    assert(!hn_board_config(HN_R7) && !hn_board_config(HN_PCBA));
    m.identity = sim;
    m.kind = HN_STOP;
    assert(hn_board_config(sim.board) == sim.config && hn_encode(&m, &frame) && hn_decode(&frame, &decoded));
#else
    assert(!hn_board_config(l3.board) && !hn_lookup_axis(l3.board, l3.config, 0));
    assert(!hn_encode(&m, &frame));
    m.identity = (hn_identity){HN_R7, HN_CONFIG_R7, 123, 456, 1};
    assert(hn_encode(&m, &frame) && hn_decode(&frame, &decoded));
#endif
    const unsigned forbidden[] = {HN_STOP, HN_HANDOVER, HN_IMU, HN_HOST_HB, HN_CMD};
    for (unsigned i = 0; i < sizeof forbidden / sizeof *forbidden; ++i) {
        m = (hn_message){.identity = l3, .kind = forbidden[i], .seq = 1};
        if (m.kind == HN_CMD) {
            m.mode = HN_ACTIVE;
            m.body.cmd.deadline_ms = 100;
        }
        assert(!hn_encode(&m, &frame));
    }
}
