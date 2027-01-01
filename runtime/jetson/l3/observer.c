// SPDX-License-Identifier: Apache-2.0
// L3 passive SIM receiver. One externally pinned session per capture process.
// stdin records: LE receiver clock (us) followed by 72 Linux CAN FD bytes.
// A zero 72-byte envelope advances virtual time even in the absence of CAN.
#include "hn_link.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

enum {
    RECORD_SIZE = 80, CANFD_BRS = 1, CANFD_FDF = 4,
    PERIOD_MS = 20, FRESH_US = 120000, SKEW_US = 2000
};

typedef struct {
    hn_identity session;
    uint64_t now, first_rx, status_rx;
    uint32_t mcu_ms, complete;
    unsigned next;  // 0 for STATUS, 1..4 for leg reports
    bool clock_set;
    hn_feedback_axis axes[HN_AXES];
} observer;

static const char boundary[] =
    "\"board\":\"L3\",\"simulation_only\":true,\"hardware_approved\":false,"
    "\"contactor_closed\":null,\"bus_mv\":null,\"estop\":null,\"body_support\":\"UNKNOWN\","
    "\"motion_allowed\":false,\"restart_allowed\":false,\"tx_frames\":0";

static bool parse_id(const char *p, uint32_t *id)
{
    uint32_t n = 0;
    if (*p == '0') return false;
    for (; *p; ++p) {
        const unsigned digit = (unsigned)(*p - '0');
        if (digit > 9 || n > (UINT32_MAX - digit) / 10) return false;
        n = n * 10 + digit;
    }
    *id = n;
    return n != 0;
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void publish(const observer *o)
{
    printf("{\"event\":\"COMPLETE\",\"valid\":true,\"seq\":%" PRIu32
           ",\"mcu_ms\":%" PRIu32 ",\"rx_us\":%" PRIu64 ",\"host_boot\":%" PRIu32
           ",\"mcu_boot\":%" PRIu32 ",\"generation\":%" PRIu32 ",%s,\"axes\":[",
           o->complete, o->mcu_ms, o->now, o->session.host_boot, o->session.mcu_boot,
           o->session.generation, boundary);
    for (unsigned i = 0; i < HN_AXES; ++i) {
        const hn_feedback_axis *a = &o->axes[i];
        printf("%s[%d,%d,%d,%d,%u]", i ? "," : "", a->q_mrad, a->dq_mrad_s,
               a->tau_mNm, a->temp_deci_c, (unsigned)a->fault);
    }
    puts("]}");
}

static const char *ingest(observer *o, const uint8_t *record)
{
    const uint64_t now = le32(record) | (uint64_t)le32(record + 4) << 32;
    if (o->clock_set && now <= o->now) return "RX_CLOCK";
    o->now = now;
    o->clock_set = true;
    // Check the previous sample before accepting another STATUS. A late
    // arrival cannot hide an expired session, even if a timer was skipped.
    if (o->complete || o->next) {
        const uint64_t offset = (uint64_t)(o->complete - (o->next == 0)) * PERIOD_MS * 1000;
        if (now - o->status_rx >= FRESH_US || now - o->first_rx >= offset + FRESH_US)
            return "TIMEOUT";
    }
    const uint32_t id = le32(record + 8);
    if (!id) {
        for (unsigned i = 12; i < RECORD_SIZE; ++i)
            if (record[i]) return "ENVELOPE";
        return NULL;
    }
    // Reject error, extended, remote, ESI, unknown flags and nonzero padding.
    if (id > 0x7ff || record[12] != HN_LEN || record[13] & ~(CANFD_BRS | CANFD_FDF) ||
        record[14] || record[15]) return "ENVELOPE";
    hn_frame frame = {.id = (uint16_t)id, .len = HN_LEN};
    memcpy(frame.data, record + 16, HN_LEN);
    hn_message m;
    if (!hn_decode(&frame, &m)) return "FRAME";
    const hn_identity *e = &o->session, *r = &m.identity;
    if (r->board != e->board || r->config != e->config || r->host_boot != e->host_boot ||
        r->mcu_boot != e->mcu_boot || r->generation != e->generation) return "SESSION";
    if (o->complete == UINT32_MAX || m.seq != o->complete + 1) return "SEQUENCE";
    if (!o->next) {
        if (m.kind != HN_STATUS) return "ORDER";
        const hn_status *s = &m.body.status;
        if (s->accepted || s->applied) return "ACTIVITY";
        if (s->fault_bits || s->rejection || (s->valid & s->flags & HN_ESTOP)) return "HAZARD";
        // L3 has no qualified safety or power measurements in this profile.
        if (s->valid || s->flags || s->bus_mv || s->battery_permille) return "UNQUALIFIED";
        if (!o->complete) o->first_rx = now;
        else if (s->mcu_ms <= o->mcu_ms || s->mcu_ms - o->mcu_ms != PERIOD_MS ||
                 now - o->first_rx + SKEW_US < (uint64_t)o->complete * PERIOD_MS * 1000)
            return "MCU_CLOCK";
        o->status_rx = now;
        o->mcu_ms = s->mcu_ms;
        o->next = 1;
        return NULL;
    }
    if (m.kind != HN_FB || m.part != o->next - 1) return "ORDER";
    if (m.body.fb.mcu_ms != o->mcu_ms) return "STAMP";
    if (m.body.fb.valid != 7) return "INCOMPLETE";
    for (unsigned i = 0; i < 3; ++i) {
        const hn_feedback_axis *a = &m.body.fb.axes[i];
        if (a->fault) return "MOTOR_FAULT";
        o->axes[m.part * 3 + i] = *a;
    }
    if (++o->next > HN_LEGS) {
        o->next = 0;
        ++o->complete;
        publish(o);
        if (fflush(stdout)) return "OUTPUT";
    }
    return NULL;
}

int main(int argc, char **argv)
{
    observer o = {.session = {.board = HN_L3, .config = HN_CONFIG_L3}};
    if (argc != 4 || !parse_id(argv[1], &o.session.host_boot) ||
        !parse_id(argv[2], &o.session.mcu_boot) || !parse_id(argv[3], &o.session.generation)) {
        fputs("Usage: observer HOST_BOOT MCU_BOOT GENERATION < capture.bin\n", stderr);
        return 2;
    }
    const char *reason = NULL;
    uint8_t record[RECORD_SIZE];
    while (!reason) {
        const size_t n = fread(record, 1, sizeof record, stdin);
        if (n == sizeof record) reason = ingest(&o, record);
        else {
            if (ferror(stdin)) reason = "INPUT";
            else if (n) reason = "TRUNCATED";
            else if (o.next) reason = "INCOMPLETE";
            else if (!o.complete) reason = "EMPTY";
            break;
        }
    }
    // No packet can clear a rejection or start a new session. Both normal
    // disconnect and failure invalidate the latest snapshot unconditionally.
    printf("{\"event\":\"%s\",\"valid\":false,\"reason\":\"%s\",\"complete\":%" PRIu32 ",%s}\n",
           reason ? "REJECT" : "END", reason ? reason : "EOF", o.complete, boundary);
    return fflush(stdout) || reason ? 1 : 0;
}
