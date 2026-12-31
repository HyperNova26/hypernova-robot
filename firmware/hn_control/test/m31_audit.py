# SPDX-License-Identifier: Apache-2.0
"""Audit M31 partial faults from IF-12, four GO buses and actual drive deliveries."""
import struct

from m23_wire_audit import _check, _command, _crc_ok, _if12, _targets, audit


def _withdrawal(row, board, number, confirmed, motor):
    """Only a motor's diagnostic bit may survive withdrawal of its measurements."""
    now = row["us"] // 1000
    _check(row["ok"] and not row["valid"] and row["sample_ms"] == now and
           row["applied"] == confirmed and row["faults"] == 1 and row["rejection"] == 0 and
           all(row[k] == [0]*12 for k in ("q", "dq", "tau")), "stale host telemetry")
    frames = row["if12"]
    _check(len(frames) == 5 and _if12(frames[0], board, 0x20, 0, number) ==
           struct.pack("<III8xIB11x", now, confirmed+1, confirmed, 1, 0), "IF-12 partial status")
    for leg, text in enumerate(frames[1:]):
        axes = b"".join(struct.pack("<8xH", int(i == motor)) for i in range(3*leg, 3*leg+3))
        _check(_if12(text, board, 0x21, leg, number) == struct.pack("<I30s2x", now, axes),
               "IF-12 partial feedback or motor diagnostic")


def _delivery(wire, us, i, tx, brake, error):
    packet = next(wire, None)
    _check(packet is not None and packet["us"] == us+43 and packet["slot"] == i and
           packet["tx"].decode() == tx, "missing, late or misrouted GO delivery")
    rx = packet["rx"].decode()
    raw = bytes.fromhex(rx)
    mode_id = (0 if brake else 0x10) + i % 3
    _check(len(raw) == 16 and _crc_ok(raw) and raw[:3] == bytes([0xfd, 0xee, mode_id]) and
           raw[11:14] == struct.pack("<bH", 30 + i % 3, int(error)), "GO feedback or motor error")
    return rx


def verify_partial(rows, board, trace, fault, slot):
    """Reconstruct the interrupted command and the one permitted brake sweep."""
    _check(fault in ("motor", "slot", "leg") and 0 <= slot < 12 and
           (fault != "leg" or slot % 3 == 0), "invalid partial fault")
    index, = (i for i, row in enumerate(rows) if row["op"] == "supply")
    prior = audit(rows[:index], board, "nominal")
    confirmed = prior["completed"]
    supply, begin = rows[index:index+2]
    event = supply["us"]
    last = rows[index-1]
    _check(last["op"] == "report" and last["valid"] and
           last["confirmed"] == confirmed and last["us"] <= event and
           supply["ok"] and not supply["stop"] and supply["confirmed"] == supply["accepted"] == confirmed
           and not supply.get("tx") and not supply.get("if12") and "error" not in supply,
           "invalid pre-fault history")
    _check(begin["op"] == "begin" and begin["ok"] and begin["us"] == event and not begin["stop"]
           and begin["args"][0] == begin["accepted"] == confirmed+1 and begin["confirmed"] == confirmed
           and not begin.get("tx") and "error" not in begin, "missing interrupted command")
    targets = _targets(begin, board)
    motor = slot if fault == "motor" else None
    lost = {"motor": set(), "slot": {slot}, "leg": set(range(slot, slot+3))}[fault]
    trip = event + 110*(slot % 3) + (250 if lost else 100)
    # Independent lane deadlines. A bad reply starts purge at +100, silence at +250.
    expected = {("send", i): event + 110*(i % 3) for i in range(12) if i % 3 <= slot % 3}
    for i in range(12):
        previous = range(i - i % 3, i)
        expected["protect", i] = trip + 250 + sum(
            500 if j in lost else 350 if j == motor else 110 for j in previous)
    deliveries = trace["deliveries"]
    _check((deliveries["us"] < event).sum() == prior["go_active"], "wrong pre-fault delivery count")
    wire = iter(deliveries[prior["go_active"]:])
    pending = {}
    active = brake = replies = errors = reports = 0
    stopped = False
    now = event
    for row in rows[index+2:]:
        op, us = row["op"], row["us"]
        _check(us >= now and "error" not in row and row["confirmed"] == confirmed and
               row["accepted"] == confirmed+1, "clock or interrupted sequence changed")
        now = us
        if not stopped and row["stop"]:
            timeout = op == "tick" and not pending
            diagnostic = op == "reply" and row["args"][0] == slot and set(pending) == {slot}
            _check(us == trip and (timeout if lost else diagnostic), "wrong stop trigger")
            stopped = True
        cause = (7, slot, 0) if lost else (12, slot, 8)
        _check((row["stop"], row["failed_slot"], row["detail"]) ==
               (cause if stopped else (0, 255, 0)), "wrong partial fault evidence")
        _check(not row.get("tx") or op in ("send", "protect"), "unexpected GO traffic")
        _check(not row.get("if12") or op == "report", "unexpected IF-12 traffic")
        if op in ("send", "protect"):
            braking = op == "protect"
            _check(row["ok"] == bool(row["tx"]) and (not row["tx"] or stopped == braking),
                   "motion after fault or premature brake")
            for key in sorted(row["tx"], key=int):
                i = int(key)
                tx = row["tx"][key]
                _check(str(i) == key and expected.pop((op, i), None) == us and i not in pending,
                       "missing, duplicate or mistimed dispatch")
                _command(tx, i, braking, targets)
                active += int(not braking)
                brake += int(braking)
                if i not in lost:
                    rx = _delivery(wire, us, i, tx, braking, i == motor)
                    pending[i] = (us+100, rx)
        elif op == "reply":
            i, rx = row["args"]
            _check(pending.pop(i, None) == (us, rx) and row["ok"] == (i != motor),
                   "wrong GO callback, time or verdict")
            replies += 1
            errors += int(i == motor)
        elif op == "report":
            _check(stopped and not expected and not pending, "early fault report")
            reports += 1
            _withdrawal(row, board, prior["reports"]+reports, confirmed, motor)
        elif op in ("support", "begin"):
            _check(stopped and not row["ok"], "motion authority restored")
        else:
            _check(op in ("partial", "tick") and row["ok"], "unexpected operation")
    _check(stopped and reports and not expected and not pending and next(wire, None) is None,
           "incomplete partial fault audit or extra delivery")
    return dict(prior=prior, confirmed=confirmed, if12_frames=4+5*reports, go_active=active,
                go_brake=brake, go_delivered=replies, go_replies=replies, motor_errors=errors,
                go_lost=active+brake-replies)
