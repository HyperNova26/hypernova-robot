// SPDX-License-Identifier: Apache-2.0
// L3 passive receiver. One externally pinned session per process.
// Replay adds an LE virtual timestamp (us) to each Linux CAN FD envelope.
// --stream uses only the local monotonic clock and an inherited local pipe.
#define _POSIX_C_SOURCE 200809L
#include "hn_link.h"
#include "hn_sim_guard.h"
#ifdef HN_L3_DATAGRAM
#include "socketcan_rx.h"
#endif

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

enum {
    ENVELOPE_SIZE = 72, RECORD_SIZE = 8 + ENVELOPE_SIZE, CANFD_BRS = 1, CANFD_FDF = 4,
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
#if defined(HN_L3_DATAGRAM) && !defined(HN_L3_UNIX_TEST)
    "\"board\":\"L3\",\"source\":\"SOCKETCAN_RX\",\"simulation_only\":false,\"hardware_approved\":false,"
#else
    "\"board\":\"L3\",\"simulation_only\":true,\"hardware_approved\":false,"
#endif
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

static const char *ingest(observer *o, const uint8_t *wire, uint64_t now, bool stream)
{
    if (!stream && o->clock_set && now <= o->now) return "RX_CLOCK";
    o->now = now;
    o->clock_set = true;
    // Check the previous sample before accepting another STATUS. A late
    // arrival cannot hide an expired session, even if a timer was skipped.
    if (!stream && (o->complete || o->next)) {
        const uint64_t offset = (uint64_t)(o->complete - (o->next == 0)) * PERIOD_MS * 1000;
        if (now - o->status_rx >= FRESH_US || now - o->first_rx >= offset + FRESH_US)
            return "TIMEOUT";
    }
    const uint32_t id = le32(wire);
    if (!id) {
        if (stream) return "ENVELOPE"; // No synthetic timer messages on the stream.
        for (unsigned i = 4; i < ENVELOPE_SIZE; ++i)
            if (wire[i]) return "ENVELOPE";
        return NULL;
    }
    // Reject error, extended, remote, ESI, unknown flags and nonzero padding.
    if (id > 0x7ff || wire[4] != HN_LEN || wire[5] & ~(CANFD_BRS | CANFD_FDF) ||
        wire[6] || wire[7]) return "ENVELOPE";
    hn_frame frame = {.id = (uint16_t)id, .len = HN_LEN};
    memcpy(frame.data, wire + 8, HN_LEN);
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
                 (!stream && now - o->first_rx + SKEW_US < (uint64_t)o->complete * PERIOD_MS * 1000))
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
        const unsigned slot = m.part * 3 + i;
        if (!hn_sim_measurement_valid(slot, a)) return "MEASUREMENT";
        // Each slot occurs exactly once per validated 20 ms group. Never
        // use a delayed or bursty reader clock to permit a larger step.
        if (o->complete && !hn_sim_travel_valid(o->axes[slot].q_mrad, a->q_mrad,
                                                0, PERIOD_MS * 1000)) return "TRAVEL";
        o->axes[slot] = *a;
    }
    if (++o->next > HN_LEGS) {
        o->next = 0;
        ++o->complete;
        publish(o);
        if (fflush(stdout)) return "OUTPUT";
    }
    return NULL;
}

#ifndef HN_L3_DATAGRAM
static const char *end_of_input(const observer *o, size_t partial)
{
    if (partial) return "TRUNCATED";
    if (o->next) return "INCOMPLETE";
    return o->complete ? NULL : "EMPTY";
}

static const char *replay(observer *o)
{
    uint8_t record[RECORD_SIZE];
    for (;;) {
        const size_t n = fread(record, 1, sizeof record, stdin);
        if (n != sizeof record) return ferror(stdin) ? "INPUT" : end_of_input(o, n);
        const uint64_t now = le32(record) | (uint64_t)le32(record + 4) << 32;
        const char *reason = ingest(o, record + 8, now, false);
        if (reason) return reason;
    }
}

static bool local_input(void)
{
    struct stat st;
    if (fstat(STDIN_FILENO, &st)) return false;
    if (S_ISFIFO(st.st_mode)) return true;
    struct sockaddr_storage peer;
    int type;
    socklen_t size = sizeof peer, len = sizeof type;
    return S_ISSOCK(st.st_mode) && !getpeername(STDIN_FILENO, (struct sockaddr *)&peer, &size)
        && peer.ss_family == AF_UNIX && !getsockopt(STDIN_FILENO, SOL_SOCKET, SO_TYPE, &type, &len)
        && type == SOCK_STREAM;
}
#endif

static bool nonblocking(int fd)
{
    const int flags = fcntl(fd, F_GETFL);
    return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

static bool monotonic_us(uint64_t *now)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts)) return false;
    *now = (uint64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
    return true;
}

static const char *receive_live(observer *o, int fd)
{
    if (fd < 0 || !nonblocking(fd)) return "INPUT";
    // A stalled diagnostic consumer must not suspend the input watchdog.
    struct stat output;
    if (fstat(STDOUT_FILENO, &output) || signal(SIGPIPE, SIG_IGN) == SIG_ERR ||
        ((S_ISFIFO(output.st_mode) || S_ISSOCK(output.st_mode)) && !nonblocking(STDOUT_FILENO)))
        return "OUTPUT";
    struct pollfd input = {.fd = fd, .events = POLLIN};
    uint8_t wire[ENVELOPE_SIZE];
#ifndef HN_L3_DATAGRAM
    size_t used = 0;
#endif
    uint64_t now, started = 0;
    if (!monotonic_us(&now)) return "RX_CLOCK";
    uint64_t deadline = now + FRESH_US;
    for (;;) {
        if (!monotonic_us(&now)) return "RX_CLOCK";
        if (now >= deadline) return "TIMEOUT";
        const int wait_ms = (int)((deadline - now + 999) / 1000);
        int ready = poll(&input, 1, wait_ms);
        if (ready < 0 && errno == EINTR) continue;
        if (ready < 0 || (input.revents & (POLLERR | POLLNVAL))) return "INPUT";
        if (!ready) continue;
#ifdef HN_L3_DATAGRAM
        uint64_t age;
        const ssize_t n = l3_receive(fd, wire, &age);
#else
        const ssize_t n = read(fd, wire + used, sizeof wire - used);
#endif
        if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
        if (n < 0) return "INPUT";
        // A wakeup can be serviced late, including when bytes arrived before a stall.
        if (!monotonic_us(&now)) return "RX_CLOCK";
        if (now >= deadline) return "TIMEOUT";
#ifdef HN_L3_DATAGRAM
        if (n != sizeof wire) return "ENVELOPE";
        if (age >= FRESH_US || age > now) return "TIMEOUT";
        if (!o->next) started = now - age;
        if (now >= started + FRESH_US) return "TIMEOUT";
#else
        if (!n) return end_of_input(o, used);
        if (!used && !o->next) started = now;
        used += (size_t)n;
        if (used != sizeof wire) continue;
        used = 0;
#endif
        const char *reason = ingest(o, wire, now, true);
        if (reason) return reason;
        // A partial STATUS or a slow drip of leg reports cannot extend the
        // previous sample. Only completed groups advance the absolute limit.
        if (!o->next) {
            deadline = started + FRESH_US;
            // Bursts may arrive together. A stream of old, slowly drained
            // groups must not keep the receiver alive indefinitely either.
            const uint64_t latest = o->first_rx + (uint64_t)o->complete * PERIOD_MS * 1000 + FRESH_US;
            if (latest < deadline) deadline = latest;
        }
    }
}

int main(int argc, char **argv)
{
    observer o = {.session = {.board = HN_L3, .config = HN_CONFIG_L3}};
#ifdef HN_L3_DATAGRAM
#ifdef HN_L3_UNIX_TEST
    const char *option = "--fixture";
#else
    const char *option = "--interface";
#endif
    if (argc != 6 || strcmp(argv[1], option) || !parse_id(argv[3], &o.session.host_boot) ||
        !parse_id(argv[4], &o.session.mcu_boot) || !parse_id(argv[5], &o.session.generation)) {
        fputs("Usage: l3-socketcan-rx --interface NAME HOST_BOOT MCU_BOOT GENERATION\n", stderr);
        return 2;
    }
    const int fd = l3_open_rx(argv[2]);
    const char *reason = receive_live(&o, fd);
    if (fd >= 0) close(fd);
#else
    const bool stream = argc > 1 && !strcmp(argv[1], "--stream");
    const int first = stream ? 2 : 1;
    if (argc != first + 3 || !parse_id(argv[first], &o.session.host_boot) ||
        !parse_id(argv[first + 1], &o.session.mcu_boot) || !parse_id(argv[first + 2], &o.session.generation)) {
        fputs(stream ? "Usage: observer --stream HOST_BOOT MCU_BOOT GENERATION\n" :
                       "Usage: observer HOST_BOOT MCU_BOOT GENERATION < capture.bin\n", stderr);
        return 2;
    }
    const char *reason = stream ? receive_live(&o, local_input() ? STDIN_FILENO : -1) : replay(&o);
#endif
    // No packet can clear a rejection or start a new session. Both normal
    // disconnect and failure invalidate the latest snapshot unconditionally.
    printf("{\"event\":\"%s\",\"valid\":false,\"reason\":\"%s\",\"complete\":%" PRIu32 ",%s}\n",
           reason ? "REJECT" : "END", reason ? reason : "EOF", o.complete, boundary);
    return fflush(stdout) || reason ? 1 : 0;
}
