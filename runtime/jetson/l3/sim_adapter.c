// SPDX-License-Identifier: Apache-2.0
// Linux ARM64 SIM endpoint. The only transport is two local emulator pipes.
// One externally pinned session, with a shared virtual millisecond epoch.
#define _POSIX_C_SOURCE 200809L
#include "hn_sim_guard.h"
#include "l3_sim_wire.h"
#include <stdio.h>
#include <sys/stat.h>
#include <unistd.h>

enum { OPEN = 1, OBSERVE, COMMAND, CUT, HANDOVER, FRESH_MS = 40, LEASE_MS = 80 };
typedef struct {
    uint32_t ok, count, confirmed, stopped;
    uint8_t data[L3_GROUP];
} result;
_Static_assert(sizeof(hn_target) == 10 && sizeof(hn_feedback_axis) == 10 &&
               sizeof(sim_input) == 380 && sizeof(result) == 376, "emulator pipe layout");

typedef struct {
    hn_identity id;
    uint32_t now, reports, sent, confirmed, sample, deadline, issued;
    bool ready, stopped;
    hn_feedback_axis axes[HN_AXES];
} session;

static bool frame(const session *s, const uint8_t *wire, hn_message *m)
{
    hn_frame f;
    return unpack_can(wire, &f) && hn_decode(&f, m) && m->seq == s->reports + 1 &&
           m->identity.host_boot == s->id.host_boot && m->identity.mcu_boot == s->id.mcu_boot &&
           m->identity.generation == s->id.generation;
}

static bool observe(session *s, const sim_input *e, result *out)
{
    hn_message m;
    if (s->ready || !frame(s, e->data, &m) || m.kind != HN_STATUS) return false;
    const hn_status status = m.body.status;
    if (status.accepted != s->sent || status.applied != s->sent || status.rejection ||
        status.fault_bits || status.flags || status.valid || status.mcu_ms > s->now ||
        s->now - status.mcu_ms >= FRESH_MS) return false;
    uint32_t sample = 0;
    hn_feedback_axis axes[HN_AXES] = {0};
    for (unsigned leg = 0; leg < HN_LEGS; ++leg) {
        if (!frame(s, e->data + (leg+1)*L3_FRAME, &m) || m.kind != HN_FB || m.part != leg ||
            m.body.fb.valid != (s->sent ? 7 : 0)) return false;
        if (!leg) sample = m.body.fb.mcu_ms;
        if (sample != m.body.fb.mcu_ms || sample > status.mcu_ms ||
            sample < s->issued || s->now - sample >= FRESH_MS) return false;
        for (unsigned i = 0; i < 3; ++i) {
            const unsigned slot = leg * 3 + i;
            const hn_feedback_axis a = m.body.fb.axes[i];
            if (a.fault) return false;
            if (!s->sent) continue;  // Startup beacon, never a joint measurement.
            if (!hn_sim_measurement_valid(slot, &a) ||
                (s->confirmed && !hn_sim_travel_valid(s->axes[slot].q_mrad, a.q_mrad,
                    (uint64_t)s->sample * 1000, (uint64_t)sample * 1000))) return false;
            axes[slot] = a;
        }
    }
    ++s->reports;
    s->sample = sample;
    s->confirmed = s->sent;
    s->ready = true;
    memcpy(s->axes, axes, sizeof axes);
    memcpy(out->data, axes, sizeof axes);
    return true;
}

static bool emit(hn_message *m, result *out)
{
    hn_frame f;
    if (!hn_encode(m, &f)) return false;
    pack_can(out->data + out->count++ * L3_FRAME, &f);
    return true;
}

static bool request(session *s, const sim_input *e, result *out)
{
    if (e->now < s->now) return false;
    s->now = e->now;
    if (!s->id.generation) {
        if (e->op != OPEN || !e->a || !e->b || !e->c) return false;
        s->id = (hn_identity){HN_L3_SIM, HN_CONFIG_L3_SIM, e->a, e->b, e->c};
        return true;
    }
    hn_message m = {.identity = s->id, .seq = s->sent + 1};
    if (e->op == CUT) {
        s->stopped = true;
        m.kind = HN_STOP;
        return emit(&m, out);
    }
    if (s->stopped || (s->sent && s->now >= s->deadline)) return false;
    if (e->op == OBSERVE) return observe(s, e, out);
    if (!s->ready || s->now - s->sample >= FRESH_MS) return false;
    if (e->op == HANDOVER && s->confirmed) {
        s->stopped = true;
        m.kind = HN_HANDOVER;
        m.seq = s->confirmed;
        return emit(&m, out);
    }
    // A grant must still be live, contiguous and unmodified. Never extend
    // the caller's absolute deadline while packaging its four fragments.
    if (e->op != COMMAND || e->a != m.seq || e->a == UINT32_MAX ||
        e->b > s->now || e->c <= s->now || e->c - e->b > LEASE_MS) return false;
    hn_target axes[HN_AXES];
    memcpy(axes, e->data, sizeof axes);
    if (!hn_sim_targets_valid(axes) || (!s->confirmed && !hn_sim_bootstrap_valid(axes))) return false;
    m.kind = HN_CMD;
    m.mode = HN_ACTIVE;
    m.body.cmd.deadline_ms = e->c;
    m.body.cmd.group_crc = hn_group_crc(axes);
    for (m.part = 0; m.part < HN_LEGS; ++m.part) {
        memcpy(m.body.cmd.axes, axes + 3*m.part, sizeof m.body.cmd.axes);
        if (!emit(&m, out)) return false;
    }
    s->sent = e->a;
    s->issued = e->b;
    s->deadline = e->c;
    s->ready = false;
    return true;
}

int main(void)
{
    struct stat input, output;
    if (fstat(STDIN_FILENO, &input) || !S_ISFIFO(input.st_mode) ||
        fstat(STDOUT_FILENO, &output) || !S_ISFIFO(output.st_mode)) return 2;
    session s = {0};
    sim_input event;
    size_t n;
    while ((n = fread(&event, 1, sizeof event, stdin)) == sizeof event) {
        result out = {0};
        out.ok = request(&s, &event, &out);
        if (!out.ok) {
            // A refused publication must never leak a prefix of a command
            // group. Priority STOP also preempts an earlier local handover.
            s.stopped = true;
            memset(&out, 0, sizeof out);
            hn_message stop = {.identity = s.id, .seq = s.sent + 1, .kind = HN_STOP};
            if (s.id.generation && !emit(&stop, &out)) return 1;
        }
        out.confirmed = s.confirmed;
        out.stopped = s.stopped;
        if (fwrite(&out, sizeof out, 1, stdout) != 1 || fflush(stdout)) return 1;
    }
    return n || ferror(stdin) ? 1 : 0;
}
