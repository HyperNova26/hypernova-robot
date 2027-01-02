// SPDX-License-Identifier: Apache-2.0
// Separate passive transport. No interface configuration, command path or
// reconnect. The AF_UNIX fixture has no code capable of opening a CAN socket.
#define _GNU_SOURCE
#include "socketcan_rx.h"

#include <errno.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#if !defined(HN_L3_OBSERVER) || !defined(HN_L3_DATAGRAM) || defined(HN_L3_SIM_DRIVE)
#error "L3 datagrams require the passive observer profile"
#endif
_Static_assert(CANFD_MTU == 72, "unexpected CAN FD layout");

int l3_open_rx(const char *interface)
{
#ifdef HN_L3_UNIX_TEST
    // The fixture configures the pair before enqueueing its first packet.
    // QEMU user mode cannot set SO_TIMESTAMPNS on an inherited socket.
    const int fd = STDIN_FILENO;
    struct sockaddr_storage peer;
    int type;
    socklen_t len = sizeof peer, n = sizeof type;
    if (strcmp(interface, "unix-test") || getpeername(fd, (struct sockaddr *)&peer, &len) ||
        peer.ss_family != AF_UNIX || getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &n) ||
        type != SOCK_DGRAM) return -1;
    return fd;
#else
    const int enable = 1;
    const unsigned index = if_nametoindex(interface);
    if (!index) return -1;  // Never bind the wildcard interface.
    const int fd = socket(AF_CAN, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, CAN_RAW);
    if (fd < 0) return -1;
    if (fd <= STDERR_FILENO) goto fail;  // Never alias a diagnostic stream.
    const canid_t mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG;
    const struct can_filter filters[] = {
        {0x110, mask}, {0x130, mask}, {0x131, mask}, {0x132, mask}, {0x133, mask}
    };
    const can_err_mask_t errors = CAN_ERR_MASK;
    const struct sockaddr_can addr = {.can_family = AF_CAN, .can_ifindex = (int)index};
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable, sizeof enable) ||
        setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof filters) ||
        setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &errors, sizeof errors)) goto fail;
    if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &enable, sizeof enable) ||
        setsockopt(fd, SOL_SOCKET, SO_RXQ_OVFL, &enable, sizeof enable)) goto fail;
    if (bind(fd, (const struct sockaddr *)&addr, sizeof addr)) goto fail;
    return fd;
fail:
    close(fd);
    return -1;
#endif
}

ssize_t l3_receive(int fd, uint8_t wire[72], uint64_t *age_us)
{
    union {
        struct cmsghdr align;
        unsigned char bytes[CMSG_SPACE(sizeof(struct timespec)) + CMSG_SPACE(sizeof(uint32_t))];
    } control;
    struct iovec iov = {.iov_base = wire, .iov_len = CANFD_MTU};
    struct msghdr msg = {.msg_iov = &iov, .msg_iovlen = 1,
                         .msg_control = control.bytes, .msg_controllen = sizeof control.bytes};
    const ssize_t size = recvmsg(fd, &msg, MSG_DONTWAIT | MSG_TRUNC);
    if (size < 0) return -1;
    // Do not join short packets, accept truncated oversized datagrams, or
    // mistake a locally looped-back STATUS for the remote MCU.
    if (size != CANFD_MTU ||
        (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC | MSG_CONFIRM | MSG_DONTROUTE))) return 0;
    struct timespec stamp = {0}, now;
    for (struct cmsghdr *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
        if (c->cmsg_level != SOL_SOCKET) continue;
        if (c->cmsg_type == SO_RXQ_OVFL) {
            errno = ENOBUFS;
            return -1;
        }
        if (c->cmsg_type == SCM_TIMESTAMPNS && c->cmsg_len == CMSG_LEN(sizeof stamp))
            memcpy(&stamp, CMSG_DATA(c), sizeof stamp);
    }
    // The kernel timestamp uses realtime. Only derive queue age here. The
    // receive loop still enforces its absolute watchdog on CLOCK_MONOTONIC.
    if (!stamp.tv_sec || clock_gettime(CLOCK_REALTIME, &now) || stamp.tv_sec > now.tv_sec ||
        (stamp.tv_sec == now.tv_sec && stamp.tv_nsec > now.tv_nsec)) {
        errno = EIO;
        return -1;
    }
    *age_us = (uint64_t)(now.tv_sec - stamp.tv_sec) * 1000000 + now.tv_nsec / 1000 - stamp.tv_nsec / 1000;
    return size;
}
