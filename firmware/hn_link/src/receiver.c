// SPDX-License-Identifier: Apache-2.0
#include "hn_receiver.h"
#include "hn_mapping.h"

#ifdef HN_L3_OBSERVER
#error "The L3 observer must not link the command receiver"
#endif

#include <string.h>

bool hn_same_identity(hn_identity a, hn_identity b)
{
    return a.board == b.board && a.config == b.config && a.host_boot == b.host_boot &&
           a.mcu_boot == b.mcu_boot && a.generation == b.generation;
}

void hn_block(hn_receiver *rx)
{
    rx->bound = rx->ready = rx->active = false;
    rx->next_part = 0;
    memset(rx->pending, 0, sizeof(rx->pending));
    memset(rx->queued, 0, sizeof(rx->queued));
    memset(rx->output, 0, sizeof(rx->output));
}

static bool bind_session(hn_receiver *rx, hn_identity id, uint32_t now_ms,
                         hn_target_validator validator)
{
    hn_block(rx);
    // A device receiver must never fall back to transport-only validation.
    if (rx->validator && !validator) {
        rx->rejection = HN_BLOCKED;
        return false;
    }
    if (!hn_lookup_axis(id.board, id.config, 0) ||
        !id.host_boot || !id.mcu_boot || id.generation <= rx->identity.generation) {
        return false;
    }
    *rx = (hn_receiver){.identity = id, .now_ms = now_ms, .bound = true, .validator = validator};
    return true;
}

bool hn_bind(hn_receiver *rx, hn_identity id, uint32_t now_ms)
{
    return bind_session(rx, id, now_ms, NULL);
}

bool hn_bind_checked(hn_receiver *rx, hn_identity id, uint32_t now_ms,
                     hn_target_validator validator)
{
    if (!validator) {
        hn_block(rx);
        rx->rejection = HN_BLOCKED;
        return false;
    }
    return bind_session(rx, id, now_ms, validator);
}

static hn_result reject(hn_receiver *rx, hn_result reason)
{
    rx->next_part = 0;  // Never fill a hole using a retry of a discarded group.
    rx->rejection = (uint8_t)reason;
    return reason;
}

hn_result hn_tick(hn_receiver *rx, uint32_t now_ms)
{
    if (!rx->bound) {
        return HN_BLOCKED;
    }
    if (now_ms < rx->now_ms) {
        hn_block(rx);
        return reject(rx, HN_CLOCK);
    }
    rx->now_ms = now_ms;
    if ((rx->active && now_ms >= rx->active_until) ||
        (rx->ready && now_ms >= rx->ready_until)) {
        hn_block(rx);
        return reject(rx, HN_DEADLINE);
    }
    if (rx->next_part && now_ms >= rx->pending_until) {
        return reject(rx, HN_DEADLINE);
    }
    return HN_OK;
}

static hn_result command(hn_receiver *rx, const hn_message *msg)
{
    const uint32_t until = msg->body.cmd.deadline_ms;
    if (msg->part == 0) {
        if (msg->seq <= rx->highest_seq) {
            return reject(rx, HN_ORDER);
        }
        rx->highest_seq = msg->seq;
        rx->next_part = 0;
        rx->pending_until = until;
        rx->group_crc = msg->body.cmd.group_crc;
    } else if (msg->seq != rx->highest_seq || msg->part != rx->next_part) {
        return reject(rx, HN_ORDER);
    }
    if (until <= rx->now_ms || until - rx->now_ms > HN_MAX_TTL_MS) {
        return reject(rx, HN_DEADLINE);
    }
    if (until != rx->pending_until || msg->body.cmd.group_crc != rx->group_crc) {
        return reject(rx, HN_MIXED);
    }
    memcpy(rx->pending + 3 * msg->part, msg->body.cmd.axes, sizeof(msg->body.cmd.axes));
    if (++rx->next_part == HN_LEGS) {
        rx->next_part = 0;
        if (hn_group_crc(rx->pending) != rx->group_crc) {
            return reject(rx, HN_MIXED);
        }
        if (rx->validator && !rx->validator(rx->pending)) {
            hn_block(rx);
            return reject(rx, HN_BLOCKED);
        }
        memcpy(rx->queued, rx->pending, sizeof(rx->queued));
        rx->accepted = msg->seq;
        rx->ready_until = until;
        rx->ready = true;
        rx->rejection = HN_OK;
    }
    return HN_OK;
}

hn_result hn_receive(hn_receiver *rx, const hn_frame *frame, uint32_t now_ms)
{
    const hn_result elapsed = hn_tick(rx, now_ms);
    if (!rx->bound) {
        return elapsed;
    }
    hn_message msg;
    if (!hn_decode(frame, &msg)) {
        return reject(rx, HN_BAD_FRAME);
    }
    if (!hn_same_identity(rx->identity, msg.identity)) {
        if (msg.identity.host_boot != rx->identity.host_boot ||
            msg.identity.mcu_boot != rx->identity.mcu_boot) {
            hn_block(rx);
        }
        return reject(rx, HN_SESSION);
    }
    if (msg.kind == HN_STOP) {
        hn_block(rx);  // Also preempts an expired partial group.
        return HN_OK;
    }
    if (msg.kind == HN_HOST_HB) {
        if (msg.seq <= rx->heartbeat_seq) {
            return reject(rx, HN_ORDER);
        }
        rx->heartbeat_seq = msg.seq;
        return HN_OK;
    }
    if (msg.kind != HN_CMD) {
        return reject(rx, HN_DIRECTION);
    }
    // Even when the first observed part is out of order, retire its sequence.
    // Otherwise that sequence could come back later with a different deadline.
    if (msg.part && msg.seq > rx->highest_seq) {
        rx->highest_seq = msg.seq;
        return reject(rx, HN_ORDER);
    }
    if (elapsed != HN_OK && msg.part != 0) {
        return elapsed;
    }
    return command(rx, &msg);
}

bool hn_apply(hn_receiver *rx, uint32_t now_ms)
{
    if (hn_tick(rx, now_ms) != HN_OK || !rx->ready) {
        return false;
    }
    memcpy(rx->output, rx->queued, sizeof(rx->output));
    rx->applied = rx->accepted;
    rx->active_until = rx->ready_until;
    rx->active = true;
    rx->ready = false;
    return true;
}
