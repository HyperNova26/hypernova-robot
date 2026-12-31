#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Recheck recorded M22 SIM traffic independently of both C/C++ peers."""
import argparse
import binascii
from collections import Counter
import json
from pathlib import Path
import struct


BUSES = {"PCBA": ("USART2", "USART3", "UART4", "UART5"),
         "R7": ("UART4", "USART1", "USART3", "UART5")}
REVERSE = bytes(int(f"{i:08b}"[::-1], 2) for i in range(256))
FAULTS = {"crc", "short", "id", "mode", "range", "motor", "duplicate", "wrong_bus",
          "old_seq", "early", "late", "loss"}


def check(ok, message):
    if not ok:
        raise ValueError(message)


def decode(text, slot, header, length):
    wire = bytes.fromhex(text)
    check(len(wire) == length and wire[:3] == bytes([header, 0xee, 0x10 + slot % 3]), "GO header")
    crc = binascii.crc_hqx(wire[:-2].translate(REVERSE), 0)
    check(wire[-2:] == bytes([REVERSE[crc >> 8], REVERSE[crc & 255]]), "GO CRC")
    ticks, = struct.unpack_from("<i", wire, 7)
    sign = 1 if slot // 3 in (0, 2) else -1
    return (sign * ticks * 6283.18 / 32768 - (slot % 3 + 1)) / 6.33


def audit_groups(path, physics):
    expected = {"synthetic": 200}
    if physics:
        expected["4999"] = 5
    seen, peer = Counter(), {}
    maximum = [0., 0.]
    for line in path.read_text().splitlines():
        row = json.loads(line)
        board, source = row.pop("board"), row["source"]
        key = board, source
        seen[key] += 1
        start = 1002400 if source == "synthetic" else 1002800
        check(row["seq"] == seen[key] and row["started_us"] == start + 20000 * (seen[key] - 1),
              "sequence or sample period")
        check(peer.setdefault((source, row["seq"]), row) == row, "board-dependent payload")
        for field in ("tx", "rx", "target_mrad", "q_mrad"):
            check(len(row[field]) == 12, "incomplete record")
        for slot in range(12):
            tx = decode(row["tx"][slot], slot, 0xfe, 17)
            rx = decode(row["rx"][slot], slot, 0xfd, 16)
            maximum[0] = max(maximum[0], abs(tx - row["target_mrad"][slot]))
            maximum[1] = max(maximum[1], abs(rx - row["q_mrad"][slot]))
    check(seen == {(board, source): n for board in BUSES for source, n in expected.items()},
          "missing or extra groups")
    check(maximum[0] < .031 and maximum[1] < .501, "wire conversion")
    return dict(groups_per_board=expected, exchanges=sum(seen.values()) * 12,
                max_target_error_mrad=maximum[0], max_feedback_error_mrad=maximum[1])


def audit_faults(path):
    seen = set()
    for line in path.read_text().splitlines():
        row = json.loads(line)
        slot, board, case = row["slot"], row["board"], row["case"]
        leg, motor = divmod(slot, 3)
        check((board, slot, case) not in seen and row["bus"] == BUSES[board][leg]
              and motor == row["id"], "unexpected device or duplicate case")
        seen.add((board, slot, case))
        check(row["accepted"] == 2 and row["confirmed"] == 1 and row["brake_answers"] == 4095,
              "partial group confirmed or missing brake reply")
        delay = 250 if case in ("late", "loss") else 82 if case == "early" else 100
        check(row["sent_us"] == 1020000 + motor * 110 and row["stopped_us"] - row["sent_us"] == delay,
              "wrong cutoff time")
        sent = row["sent"]
        answered = row["answered"]
        check(0 <= sent <= 4095 and sent & (1 << slot) and answered & ~sent == 0
              and row["uncertain"] == sent ^ answered, "inconsistent masks")
        check(bool(answered & (1 << slot)) == (case == "duplicate"), "incorrect failed slot")
        check(row["last_us"] == [(1020000 if answered & (1 << i) else 1000000) + 110 * (i % 3) + 100
                                 for i in range(12)], "wrong per-axis response times")
    check(seen == {(b, s, f) for b in BUSES for s in range(12) for f in FAULTS}, "coverage")
    return len(seen)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--physics", action="store_true")
    args = cli.parse_args()
    summary = audit_groups(args.folder / "groups.jsonl", args.physics)
    summary.update(fault_cases=audit_faults(args.folder / "events.jsonl"),
                   simulation_only=True, hardware_approved=False, policy_approved=False)
    print(json.dumps(summary, allow_nan=False))
    (args.folder / "audit.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
