# SPDX-License-Identifier: Apache-2.0
"""Offline M23 bus audit. No imports from the controller, motor or physics peers."""
import binascii
import math
import struct


_BOARDS = {"PCBA": (0x81, 0x50434201), "R7": (0x82, 0x52370001), "L3_SIM": (0x84, 0x4c335301)}
_ALL = (1 << 12) - 1


def _check(condition, why):
    if not condition:
        raise ValueError(why)


def _f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def _nearest(value):
    return int(math.copysign(math.floor(abs(value) + .5), value))


def _if12(text, board, kind, part, seq):
    wire = bytes.fromhex(text)
    bus_id = {0x10: 0x080, 0x11: 0x120, 0x13: 0x081, 0x20: 0x110, 0x21: 0x130}[kind] + part
    code, config = _BOARDS[board]
    header = struct.pack("<4B5I2B", 1, kind, code, 1, config, 123, 456, 1, seq,
                         part, 0xa5 if kind == 0x11 else 0)
    _check(len(wire) == 64 and wire[:26] == header, "IF-12 session, mode or sequence")
    crc = binascii.crc_hqx(struct.pack("<H", bus_id) + wire[:62], 0xffff)
    _check(wire[62:] == struct.pack("<H", crc), "IF-12 CRC")
    return wire[26:62]


def _targets(row, board):
    seq, issued, expires, *positions = row["args"]
    _check(len(positions) == 12 and issued <= row["us"] < expires and expires - issued <= 80000,
           "motion grant")
    deadline = expires // 1000 - 2
    _check(row["deadline_ms"] == deadline and row["us"] + 1000 <= deadline * 1000,
           "reissued or expired IF-12 deadline")
    _check(len(row["if12"]) == 4, "partial IF-12 command")
    frames = [_if12(text, board, 0x11, i, seq) for i, text in enumerate(row["if12"])]
    q = [_nearest(_f32(x) * 1000) for x in positions]
    if board == "L3_SIM" and seq == 1:
        _check(q == [100, 800, -1500, -100, 800, -1500, 100, 1000, -1500, -100, 1000, -1500],
               "invalid L3 SIM bootstrap")
    axes = b"".join(struct.pack("<hhhHH", angle, 0, 0, 2500, 500) for angle in q)
    crc = binascii.crc_hqx(axes, 0xffff)
    for i, frame in enumerate(frames):
        _check(frame == struct.pack("<I30sH", deadline, axes[30*i:30*i+30], crc),
               "IF-21 conversion, IF-12 deadline or group CRC")
    return q


def _crc_ok(wire):
    # Reflected CCITT, initial 0. Check the residue including the little-endian CRC.
    crc = 0
    for byte in wire:
        crc ^= byte
        for _ in range(2):
            crc = (crc >> 4) ^ ((crc & 15) * 0x1081)
    return crc == 0


def _command(text, slot, brake, targets):
    wire = bytes.fromhex(text)
    mode = 0 if brake else 0x10
    _check(len(wire) == 17 and _crc_ok(wire) and wire[:3] == bytes([0xfe, 0xee, mode + slot % 3]),
           "GO command header or CRC")
    if brake:
        _check(not any(wire[3:15]), "nonzero brake payload")
        return 0.
    torque, velocity, ticks, kp, kd = struct.unpack_from("<hhiHH", wire, 3)
    _check((torque, velocity, kp, kd) == (0, 0, 798, 15), "GO active drive or PD conversion")
    sign = 1 if slot // 3 in (0, 2) else -1
    q = (sign * ticks * 6283.18 / 32768 - (slot % 3 + 1)) / 6.33
    error = abs(q - targets[slot])
    _check(error < .031, "GO target angle")
    return error


def _feedback(wire, slot, brake):
    mode = 0 if brake else 0x10
    _check(len(wire) == 16 and wire[:3] == bytes([0xfd, 0xee, mode + slot % 3]),
           "GO feedback header")
    tau, dq, q, temp, error = struct.unpack_from("<hhibH", wire, 3)
    _check(error == 0 and temp == 30 + slot % 3, "GO sensor error")
    sign = 1 if slot // 3 in (0, 2) else -1
    return ((sign * q * 6283.18 / 32768 - (slot % 3 + 1)) / 6.33,
            sign * dq * 6283.18 / 256 / 6.33, sign * tau * 6330 / 256, temp * 10)


def _report(row, board, number, started, measurements):
    _check(len(row["if12"]) == 5 and row["ok"], "incomplete or stale host report")
    status = _if12(row["if12"][0], board, 0x20, 0, number)
    now = row["us"] // 1000
    _check(row["faults"] == int(row["stop"] not in (0, 1) or bool(row["brake_failed"])) and
           row["rejection"] == (4 if row["stop"] == 3 else 0), "host diagnostics")
    _check(status == struct.pack("<III8xIB11x", now, row["accepted"], row["confirmed"],
                                  row["faults"], row["rejection"]), "IF-12 STATUS")
    valid = row["stop"] == 0 and row["confirmed"] > 0
    stamp = started // 1000 if valid else now
    _check(row["valid"] == valid and row["sample_ms"] == stamp and
           row["applied"] == row["confirmed"], "host stamp or completion")
    _check(all(len(row[k]) == 12 for k in ("q", "dq", "tau")), "host observation shape")
    maximum = 0.
    for leg, text in enumerate(row["if12"][1:]):
        fb = _if12(text, board, 0x21, leg, number)
        _check(struct.unpack_from("<I", fb)[0] == stamp and
               fb[34:] == bytes([7 if valid else 0, 0]), "IF-12 FB validity or timestamp")
        for j in range(3):
            i = 3 * leg + j
            *measured, temp, error = struct.unpack_from("<hhhhH", fb, 4 + 10*j)
            if valid:
                reference = measurements[i]
                maximum = max(maximum, *(abs(x-y) for x, y in zip(measured, reference)))
                _check(maximum < .505 and temp == reference[3] and not error, "GO to IF-12 conversion")
            else:
                _check(not any(measured) and not temp and not error, "stale invalid observation")
            _check(all(row[k][i] == value / 1000 for k, value in zip(("q", "dq", "tau"), measured)),
                   "IF-12 to host conversion")
    return maximum


def _stop_event(row, pending, deadline):
    """Associate the first stop with the actual CUT, expired grant or missing/bad reply."""
    us, op, reason = row["us"], row["op"], row["stop"]
    if reason == 1:
        _check(op == "cut", "no IF-21 CUT")
        return 255, 0
    if reason == 2:
        _check(op == "interlock", "no local interlock")
        return 255, 0
    if reason == 3:
        _check(op == "tick" and deadline and us >= deadline, "unexpired IF-12 grant")
        return 255, 0
    if reason in (7, 8):
        sent, slot = min((stamp, i) for i, (stamp, brake) in pending.items() if not brake)
        late = op == "reply" and row["args"][0] == slot
        _check(us - sent >= 250 and reason == (8 if late else 7), "reply timeout cause")
        return slot, 0
    if reason == 13:
        _check(op in ("bus_off", "dma_error") and set(pending) == {0, 3, 6, 9}
               and all(not brake and us - sent == 60 for sent, brake in pending.values()),
               "peripheral failure outside hip RX window")
        return (255 if op == "bus_off" else 9), 0
    _check(reason == 12 and op == "reply" and not _crc_ok(bytes.fromhex(row["args"][1])),
           "missing CRC error")
    return row["args"][0], 4


def audit(rows, board, case):
    """Verify the serialized event log and reconstruct both active and brake masks."""
    _check(board in _BOARDS and rows and rows[0]["op"] == "boot", "no boot or unknown board")
    sent = answered = braking = braked = failed = 0
    accepted = confirmed = stop = stopped_us = reports = completed = 0
    if12 = tx = brake_tx = replies = corrupt = 0
    max_target = max_feedback = 0.
    now = started = deadline = 0
    pending, measurements, turnaround = {}, {}, {}
    failed_slot, detail = 255, 0
    targets = []
    for index, row in enumerate(rows):
        op, us = row["op"], row["us"]
        _check(us >= now and "error" not in row, "nonmonotonic or malformed event")
        now = us
        _check(not stop or row["stop"] == stop, "stop reason overwritten")
        if not stop and row["stop"]:
            stop, stopped_us = row["stop"], us
            failed_slot, detail = _stop_event(row, pending, deadline)
        _check((row["failed_slot"], row["detail"]) == (failed_slot, detail), "lost fault evidence")
        for i, (start, brake) in pending.items():
            if brake and us - start >= 250:
                failed |= 1 << i
        if12 += len(row.get("if12", ()))
        if op == "boot":
            _check(index == 0 and row["ok"], "unexpected rebind")
        elif op == "begin":
            _check(not stop and row["ok"] and accepted == confirmed and row["args"][0] > accepted,
                   "out of order or unauthorized command")
            targets = _targets(row, board)
            accepted, started = row["args"][0], us
            deadline = row["deadline_ms"] * 1000
            sent = answered = 0
            measurements.clear()
        elif op == "cut":
            _check(row["ok"] and stop == 1 and len(row["if12"]) == 1 and
                   not any(_if12(row["if12"][0], board, 0x10, 0, accepted + 1)), "invalid CUT")
        elif op in ("bus_off", "dma_error"):
            _check(op == case and row["ok"] and stop == 13 and stopped_us == us and
                   row["can_fault"] == int(op == "bus_off") and not row["active_ports"],
                   "failed peripheral isolation")
            pending.clear()
        elif op in ("interlock", "release"):
            _check(row["ok"] and stop == 2 and not row.get("if12"), "local interlock released a halt")
        elif op in ("send", "brake"):
            brake = op == "brake"
            _check(row["ok"] == bool(row["tx"]), "transmit result")
            for key, text in row["tx"].items():
                i = int(key)
                _check(0 <= i < 12 and str(i) == key, "GO slot")
                bit = 1 << i
                old, received = (braking, braked) if brake else (sent, answered)
                _check(not old & bit and (i % 3 == 0 or (received | (failed if brake else 0)) & (bit >> 1)),
                       "duplicate or overlapping requests")
                _check(us >= turnaround.get(i // 3, 0), "half-duplex turnaround")
                if brake:
                    _check(stop and us >= stopped_us + 250, "premature brake")
                    braking |= bit
                    brake_tx += 1
                else:
                    _check(not stop and accepted != confirmed and us < min(deadline, started + 1000),
                           "old or expired GO motion")
                    sent |= bit
                    tx += 1
                max_target = max(max_target, _command(text, i, brake, targets))
                pending[i] = us, brake
        elif op == "reply":
            i, text = row["args"]
            _check(i in pending, "unsolicited reply")
            dispatched, brake = pending.pop(i)
            wire = bytes.fromhex(text)
            lag = us - dispatched
            crc = _crc_ok(wire)
            corrupt += int(not crc)
            replies += 1
            _check(row["ok"] == (crc and 83 <= lag < 250 and (brake or not stop)),
                   "unexpected reply acceptance")
            values = _feedback(wire, i, brake)
            if brake:
                if row["ok"]:
                    braked |= 1 << i
                else:
                    failed |= 1 << i
            elif row["ok"]:
                _check(us < min(deadline, started + 1000), "late completion")
                measurements[i] = values
                answered |= 1 << i
                if answered == _ALL:
                    confirmed = accepted
                    completed += 1
            if row["ok"]:
                turnaround[i // 3] = us + 5
        elif op == "report" and stop == 13 and case == "bus_off":
            _check(not row["ok"] and not row["if12"] and not row["valid"], "reported over failed CAN")
        elif op == "report":
            reports += 1
            maximum = _report(row, board, reports, started, measurements)
            max_feedback = max(max_feedback, maximum)
        else:
            _check(op == "tick" and row["ok"], "unrecognized event")
        _check((sent, answered, braking, braked, failed) ==
               (row["sent"], row["answered"], row["brake_sent"], row["brake_answered"],
                row["brake_failed"]), "controller sent/answered masks")
        _check((accepted, confirmed) == (row["accepted"], row["confirmed"]),
               "controller accepted/confirmed sequence")
    _check(completed and reports and (stop or accepted == confirmed), "unfinished loop")
    _check(corrupt == int(case == "crc"), "unexpected GO CRC corruption")
    return dict(if12_frames=if12, go_active=tx, go_brake=brake_tx, go_replies=replies,
                crc_errors=corrupt, completed=completed, reports=reports,
                max_target_error_mrad=max_target, max_feedback_error_if12_units=max_feedback)
