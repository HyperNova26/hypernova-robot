#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Exercise the passive L3 stream on local pipes and a Unix socket, without a CAN device."""
import json
from pathlib import Path
import select
import socket
import subprocess
import sys
import time

# Isolated Python (-I) does not put this script's directory on sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from check import AXES, SESSION, check, group

WATCHDOG_MS = 120


def wire(*args, **kwargs):
    # Strip the virtual clock from every replay record, not just the first one.
    return b"".join(record[8:] for record in group(*args, **kwargs))


def snapshot(proc, rows):
    check(select.select([proc.stdout], [], [], 3)[0], "no live snapshot")
    rows.append(json.loads(proc.stdout.readline()))
    check(rows[-1]["event"] == "COMPLETE" and proc.poll() is None, rows[-1])


def fragmented(proc, rows):
    # Stay connected for longer than the initial deadline. Split inside both
    # the CAN header and payload, and require output before sending more.
    for seq in range(2, 9):
        data = wire(seq)
        time.sleep(0.015)
        proc.stdin.write(data[:3])
        time.sleep(0.003)
        proc.stdin.write(data[3:-1])
        time.sleep(0.002)
        proc.stdin.write(data[-1:])
        snapshot(proc, rows)


def late_tail(proc, rows):
    # A fresh STATUS and three legs must not extend the previous snapshot.
    # A watchdog rearmed by partial data would accept the final byte here.
    data = wire(2)
    time.sleep(0.070)
    proc.stdin.write(data[:-1])
    time.sleep(0.075)
    try:
        proc.stdin.write(data[-1:])
    except BrokenPipeError:
        pass  # The observer may already have rejected and exited.


def backlog(proc, rows):
    # Each group arrives less than 120 ms after the last, but the MCU clock
    # advances only 20 ms. The third group would be over 120 ms behind.
    for seq in (2, 3):
        time.sleep(.09)
        try:
            proc.stdin.write(wire(seq))
        except BrokenPipeError:
            break
        if seq == 2:
            snapshot(proc, rows)


def run(program):
    cases = 0

    def expect(data, reason, count=0, *, session=SESSION, after_first=None, stdin=subprocess.PIPE):
        nonlocal cases
        rows = []
        start = time.monotonic_ns() // 1000
        with subprocess.Popen([*program, "--stream", *map(str, session)], stdin=stdin,
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0) as proc:
            try:
                if proc.stdin:
                    if data:
                        proc.stdin.write(data)
                    if after_first:
                        snapshot(proc, rows)
                        after_first(proc, rows)
                    if reason != "TIMEOUT":
                        proc.stdin.close()
                # In silence cases, leave the writer open until the receiver
                # exits on its own. communicate() here would fake an EOF.
                proc.wait(timeout=3)
                end = time.monotonic_ns() // 1000
                rows.extend(json.loads(line) for line in proc.stdout)
                errors = proc.stderr.read()
                check(proc.returncode == int(reason != "EOF") and not errors,
                      reason, proc.returncode, errors[:256])
            finally:
                if proc.poll() is None:
                    proc.kill()
        check(len(rows) == count + 1, reason, rows)
        for row in rows:
            check(row["board"] == "L3" and row["simulation_only"] is True
                  and row["hardware_approved"] is False and row["tx_frames"] == 0
                  and row["motion_allowed"] is False and row["restart_allowed"] is False
                  and row["body_support"] == "UNKNOWN" and row["estop"] is None
                  and row["contactor_closed"] is None and row["bus_mv"] is None, row)
        previous = start
        for seq, row in enumerate(rows[:-1], 1):
            check(row["event"] == "COMPLETE" and row["valid"] is True and row["seq"] == seq
                  and row["axes"] == AXES and row["mcu_ms"] == 100 + (seq - 1) * 20
                  and (row["host_boot"], row["mcu_boot"], row["generation"]) == session
                  and previous <= row["rx_us"] <= end, row)
            previous = row["rx_us"]
        terminal = rows[-1]
        check(terminal["event"] == ("END" if reason == "EOF" else "REJECT")
              and terminal["reason"] == reason and terminal["valid"] is False
              and terminal["complete"] == count and "axes" not in terminal, reason, terminal)
        if reason == "TIMEOUT":
            check(end - start >= WATCHDOG_MS * 1000, "premature timeout", end - start)
        cases += 1

    first, second = wire(), wire(2)
    for silent in (b"", first[:1], first[:-72]):
        expect(silent, "TIMEOUT")
    expect(first, "TIMEOUT", 1)
    expect(first, "TIMEOUT", 1, after_first=late_tail)
    expect(first, "TIMEOUT", 2, after_first=backlog)
    expect(first, "EOF", 8, after_first=fragmented)
    expect(first + second, "EOF", 2)
    expect(b"", "EMPTY")
    expect(first + second[:71], "TRUNCATED", 1)
    expect(first + second[:-72], "INCOMPLETE", 1)
    expect(bytes(72), "ENVELOPE")
    expect(first + first, "SEQUENCE", 1)
    expect(first + wire(2, stamp=121), "MCU_CLOCK", 1)
    expect(b"", "INPUT", stdin=subprocess.DEVNULL)
    for new in ((124, 456, 1), (123, 457, 1), (123, 456, 2)):
        expect(first + wire(2, session=new) + second, "SESSION", 1)
        expect(first + wire(session=new), "SESSION", session=new)
        expect(wire(session=new), "EOF", 1, session=new)
    sender, receiver = socket.socketpair()
    with sender, receiver:
        sender.settimeout(3)
        sender.sendall(first)
        sender.shutdown(socket.SHUT_WR)
        expect(b"", "EOF", 1, stdin=receiver)
        receiver.close()
        check(sender.recv(1) == b"", "observer transmitted on input socket")
    return dict(simulation_only=True, hardware_approved=False, tx_frames=0,
                checks=cases, watchdog_ms=WATCHDOG_MS)


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3):
        raise SystemExit("Usage: check_stream.py [QEMU_AARCH64] OBSERVER")
    print(json.dumps(run(sys.argv[1:]), sort_keys=True))
