#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Test the passive datagram receiver on AF_UNIX only. No CAN endpoint."""
import json
from pathlib import Path
import socket
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check import AXES, SESSION, alter, check, group


def run(program):
    command = [*program, "--fixture", "unix-test", *map(str, SESSION)]
    first = [record[8:] for record in group(flags=5)]
    cases = 0

    def expect(frames, reason, *, complete=0, stale=False):
        nonlocal cases
        rx, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        with rx, peer:
            # Enable kernel timestamps before enqueueing the first datagram.
            rx.setsockopt(socket.SOL_SOCKET, getattr(socket, "SO_TIMESTAMPNS", 35), 1)
            rx.setsockopt(socket.SOL_SOCKET, getattr(socket, "SO_RXQ_OVFL", 40), 1)
            for frame in frames:
                check(peer.send(frame) == len(frame), "short test write")
            if stale:
                time.sleep(.15)
            child = subprocess.run(command, stdin=rx, capture_output=True, timeout=4)
            rows = [json.loads(line) for line in child.stdout.splitlines()]
            check(child.returncode == 1 and not child.stderr and len(rows) == complete + 1,
                  reason, child.returncode, child.stderr, rows)
            for row in rows:
                check(row["board"] == "L3" and row["simulation_only"] and not row["hardware_approved"]
                      and not row["motion_allowed"] and not row["restart_allowed"]
                      and row["tx_frames"] == 0 and row["body_support"] == "UNKNOWN", row)
            for seq, row in enumerate(rows[:-1], 1):
                check(row["event"] == "COMPLETE" and row["valid"] and row["seq"] == seq
                      and row["axes"] == AXES, row)
            end = rows[-1]
            check(end["event"] == "REJECT" and not end["valid"] and end["complete"] == complete
                  and end["reason"] == reason and "axes" not in end, reason, end)
            peer.setblocking(False)
            try:
                received = peer.recv(256)
            except BlockingIOError:
                received = None
            check(received is None, "receiver transmitted a datagram")
        cases += 1

    expect([], "TIMEOUT")
    expect(first, "TIMEOUT", complete=1)
    second = [record[8:] for record in group(2)]
    expect(first + second, "TIMEOUT", complete=2)
    expect(first + second[:-1], "TIMEOUT", complete=1)
    expect(first, "TIMEOUT", stale=True)
    expect([first[0][:16], first[0][16:]], "ENVELOPE")
    expect([first[0] + b"\x00"], "ENVELOPE")
    expect([b""], "ENVELOPE")
    expect([bytes(72)], "ENVELOPE")
    expect([first[0][:3] + b"\x80" + first[0][4:]], "ENVELOPE")
    expect([first[0][:5] + b"\x02" + first[0][6:]], "ENVELOPE")
    expect([first[0], first[2]], "ORDER")
    expect([first[0][:-1] + bytes([first[0][-1] ^ 1])], "FRAME")
    expect([alter(group()[0], 2, 0x84)[8:]], "FRAME")
    expect([group(session=(123, 999, 1))[0][8:]], "SESSION")
    expect(first + first, "SEQUENCE", complete=1)
    refused = subprocess.run(command, input=b"".join(first), capture_output=True, timeout=4)
    check(refused.returncode == 1 and json.loads(refused.stdout)["reason"] == "INPUT",
          "accepted a byte stream as CAN datagrams")
    return dict(checks=cases+1, simulation_only=True, hardware_approved=False,
                transport="AF_UNIX", tx_frames=0)


if __name__ == "__main__":
    print(json.dumps(run(sys.argv[1:]), sort_keys=True))
