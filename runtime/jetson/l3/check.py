#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Black-box tests of the L3 receive process with independently packed IF-12 records."""
import binascii
import json
import struct
import subprocess
import sys

SESSION = (123, 456, 1)
CAN = struct.Struct("<QI4B64s")
AXES = [[(100, 800, -1500)[i % 3] + i, 2000 - i, -3000 + i, 230 + i, 0] for i in range(12)]


def envelope(now, can_id, content, flags=0):
    crc = binascii.crc_hqx(struct.pack("<H", can_id) + content, 0xffff)
    return CAN.pack(now, can_id, 64, flags, 0, 0, content + struct.pack("<H", crc))


def group(seq=1, *, start=None, stamp=None, session=SESSION, flags=0):
    """Use distinct RX and MCU epochs. Keep all four leg payloads distinguishable."""
    if start is None:
        start = 10_000_000 + 20_000 * (seq - 1)
    if stamp is None:
        stamp = 100 + 20 * (seq - 1)
    frames = []
    for i in range(5):
        part = max(i - 1, 0)
        header = struct.pack("<4B5I2BI", 1, 0x21 if i else 0x20, 0x83, 1, 0x4c330001,
                             *session, seq, part, 0, stamp)
        if i:
            raw = b"".join(struct.pack("<hhhhH", *v) for v in AXES[3*part:3*part+3])
            frames.append(envelope(start + i*100, 0x130 + part, header + raw + b"\x07\x00", flags))
        else:
            frames.append(envelope(start, 0x110, header + bytes(32), flags))
    return frames


def alter(frame, offset, value):
    """Repair the checksum so field-level failures exercise the intended validation."""
    now, can_id, _, flags, _, _, payload = CAN.unpack(frame)
    data = bytearray(payload[:62])
    data[offset] = value
    return envelope(now, can_id, data, flags)


def tick(us):
    return struct.pack("<Q72x", us)


def measurement(frame, offset, value):
    lo, hi = struct.pack("<h", value)
    return alter(alter(frame, offset, lo), offset+1, hi)


def check(ok, *context):
    if not ok:
        raise ValueError(context)


def run(program):
    cases = 0

    def expect(frames, reason="EOF", count=0, session=SESSION):
        nonlocal cases
        result = subprocess.run([*program, *map(str, session)], input=b"".join(frames),
                                capture_output=True, timeout=10)
        rows = [json.loads(line) for line in result.stdout.splitlines()]
        check(result.returncode == int(reason != "EOF") and not result.stderr, reason,
              result.returncode, result.stderr[:256])
        check(len(rows) == count + 1, reason, rows)
        for row in rows:
            check(row["board"] == "L3" and row["simulation_only"] is True
                  and row["hardware_approved"] is False and row["tx_frames"] == 0
                  and row["motion_allowed"] is False and row["restart_allowed"] is False
                  and row["body_support"] == "UNKNOWN" and row["estop"] is None
                  and row["contactor_closed"] is None and row["bus_mv"] is None, row)
        for n, row in enumerate(rows[:-1], start=1):
            check(row["event"] == "COMPLETE" and row["valid"] is True and row["seq"] == n
                  and row["axes"] == AXES and row["mcu_ms"] == 100 + (n-1)*20
                  and (row["host_boot"], row["mcu_boot"], row["generation"]) == session, row)
        end = rows[-1]
        check(end["event"] == ("END" if reason == "EOF" else "REJECT")
              and end["reason"] == reason and end["valid"] is False and end["complete"] == count
              and "axes" not in end, reason, end)
        cases += 1
        return rows

    first, second = group(), group(2)
    good = expect(first + second + group(3), count=3)
    check(good[2]["rx_us"] == 10_040_400, good)
    for flags in (1, 4, 5):
        expect(group(flags=flags), count=1)
    expect(group(start=2**64-401), count=1)
    expect([], "EMPTY")
    expect([tick(7)], "EMPTY")
    expect(first + [second[0][:79]], "TRUNCATED", 1)
    for length in range(1, 5):
        expect(first[:length], "INCOMPLETE")
    for i in range(5):
        damaged = bytearray(first[i])
        damaged[-1] ^= 1
        expect(first[:i] + [damaged] + second, "FRAME")
        # Reject stale fragments even when they have a fresh capture timestamp.
        expect(first + second[:i] + [alter(second[i], 20, 1)] + group(3), "SEQUENCE", 1)
    expect(first + group(3), "SEQUENCE", 1)
    expect(first[:1] + first[2:], "ORDER")
    expect(first[:2] + [alter(first[1], 26, 101)], "RX_CLOCK")
    expect(first[:2] + [alter(first[2], 26, 99)], "STAMP")
    expect(first[:2] + [alter(first[2], 60, 3)], "INCOMPLETE")
    expect(first[:4] + [alter(first[4], 58, 1)], "MOTOR_FAULT")
    for field, value in ((30, 3539), (32, 30003), (34, -23713), (50, 0)):
        expect(first[:1] + [measurement(first[1], field, value)], "MEASUREMENT")
    expect(first + second[:1] + [measurement(second[1], 30, 702)], "TRAVEL", 1)
    expect(first + second[:1] + [measurement(second[1], 30, 701)], "INCOMPLETE", 1)
    expect(first + [tick(10_119_999)], count=1)
    expect(first + [tick(10_120_000)] + second, "TIMEOUT", 1)
    expect(first + group(2, start=10_120_000), "TIMEOUT", 1)
    expect(first[:3] + [tick(10_120_000)], "TIMEOUT")
    expect(first + group(2, start=10_001_000), "MCU_CLOCK", 1)
    for bad in (100, 0, 121):
        expect(first + group(2, stamp=bad), "MCU_CLOCK", 1)
    # Cumulative receive delays may exceed the sample budget without one long gap.
    expect(first + group(2, start=10_090_000) + group(3, start=10_140_000), "TIMEOUT", 2)
    for offset, value, reason in ((2, 0x82, "FRAME"), (4, 2, "FRAME"), (25, 0xa5, "FRAME"),
                                  (30, 1, "ACTIVITY"), (34, 1, "ACTIVITY"), (38, 3, "UNQUALIFIED"),
                                  (40, 1, "UNQUALIFIED"), (42, 1, "UNQUALIFIED"),
                                  (44, 1, "UNQUALIFIED"), (46, 1, "HAZARD"), (50, 1, "HAZARD"),
                                  (51, 1, "FRAME")):
        expect([alter(first[0], offset, value)] + first[1:], reason)
    expect([alter(alter(first[0], 38, 1), 40, 1)], "HAZARD")
    # Keep the ID, mode, deadline and CRC consistent. The profile must
    # reject every message type outside of the two observation types.
    for kind, can_id in ((0x10, 0x080), (0x11, 0x120), (0x12, 0x100), (0x13, 0x081), (0x22, 0x140)):
        mode, deadline = (0xa5, 100) if kind == 0x11 else (0, 0)
        payload = struct.pack("<4B5I2BI32x", 1, kind, 0x83, 1, 0x4c330001, *SESSION, 1, 0, mode, deadline)
        expect([envelope(1, can_id, payload)], "FRAME")
    for offset, value in ((9, 8), (11, 0x20), (11, 0x40), (11, 0x80), (12, 63),
                          (13, 2), (13, 0x10), (14, 1), (15, 1)):
        damaged = bytearray(first[0])
        damaged[offset] = value
        expect([damaged], "ENVELOPE")
    for new in ((124, 456, 1), (123, 457, 1), (123, 456, 2)):
        expect(first + group(2, session=new) + group(3), "SESSION", 1)
        expect(first + second[:3] + group(2, session=new)[3:], "SESSION", 1)
        expect(first, "SESSION", session=new)
        expect(group(session=new), count=1, session=new)
    for value in ("0", "", "+1", "01", "-1", " 1", "4294967296", "3a"):
        result = subprocess.run([*program, "123", "456", value], input=b"".join(first),
                                capture_output=True, timeout=10)
        check(result.returncode == 2 and not result.stdout, value)
        cases += 1
    return dict(simulation_only=True, hardware_approved=False, tx_frames=0, checks=cases)


if __name__ == "__main__":
    if len(sys.argv) not in (2, 3):
        raise SystemExit("Usage: check.py [QEMU_AARCH64] OBSERVER")
    print(json.dumps(run(sys.argv[1:]), sort_keys=True))
