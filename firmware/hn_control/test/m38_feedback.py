# SPDX-License-Identifier: Apache-2.0
"""HYPER v1 R7 SIM adapter. A valid observation never grants motion."""
import struct
from dataclasses import dataclass

from m23_wire_audit import _check, _if12

_ROUND_US = 20_000
_CONTACTOR, _VMOT, _BATTERY = 2, 16, 32  # hn_link.h
_CLEAR = dict(faults=0, rejection=0, stop=0, sent=0xfff, answered=0xfff, failed_slot=255,
              brake_sent=0, brake_answered=0, brake_failed=0, detail=0)


@dataclass(frozen=True, slots=True)
class DeviceFeedback:
    """One complete round in leg-major order, in rad, rad/s and Nm."""

    sample_ms: int
    status_ms: int
    applied: int
    q: tuple[float, ...]
    dq: tuple[float, ...]
    tau: tuple[float, ...]
    bus_volts: float | None
    battery_fraction: float | None


def decode_feedback(report: dict, seq: int, now: int) -> DeviceFeedback:
    """Require the last completed round at the upcoming SIM tick (now in us)."""
    _check(type(seq) is int and 2 <= seq <= 0xffffffff and type(now) is int and
           now >= _ROUND_US and now % 1000 == 0, "invalid R7 tick")
    try:
        return _decode(report, seq, now)
    except (KeyError, TypeError, IndexError, OverflowError, struct.error) as exc:
        raise ValueError("malformed R7 feedback") from exc


def _decode(report, seq, now):
    previous = seq - 1
    stamp = (now - _ROUND_US) // 1000
    expected = dict(_CLEAR, accepted=previous, confirmed=previous, applied=previous, sample_ms=stamp)
    _check(report["ok"] is True and report["valid"] is True and
           all(type(report[k]) is int and report[k] == v for k, v in expected.items()),
           "incomplete R7 report")
    frames = report["if12"]
    # The boot report has wire sequence 1. Each completed round adds one report.
    _check(len(frames) == 5, "incomplete IF-12 report")
    status = _if12(frames[0], "R7", 0x20, 0, seq)
    (status_ms, accepted, applied, valid, flags, mv, permille, faults, rejection,
     reserved) = struct.unpack("<III4HIB11s", status)
    # Missing signals are unknown in the legacy SIM. The only allowed asserted
    # flag is a confirmed closed contactor. E-stop, dock or charge blocks gait.
    _check(stamp <= status_ms < now // 1000 and accepted == applied == previous and
           valid <= 63 and flags == (valid & _CONTACTOR) and permille <= 1000 and
           (not valid & _VMOT or mv > 0) and not faults and not rejection and
           reserved == bytes(11), "R7 STATUS")
    vectors = [report[k] for k in ("q", "dq", "tau")]
    _check(all(len(v) == 12 for v in vectors), "incomplete R7 axes")
    axes = []
    for leg, frame in enumerate(frames[1:]):
        fb = _if12(frame, "R7", 0x21, leg, seq)
        _check(struct.unpack_from("<I", fb)[0] == stamp and fb[34:] == b"\x07\x00", "stale R7 FB")
        for q, dq, tau, _, error in struct.iter_unpack("<hhhhH", fb[4:34]):
            i = len(axes)
            measured = (q / 1000, dq / 1000, tau / 1000)
            _check(not error and all(type(v[i]) in (int, float) and v[i] == value
                                     for v, value in zip(vectors, measured)), "R7 axis mismatch")
            axes.append(measured)
    return DeviceFeedback(stamp, status_ms, applied, *zip(*axes),
                          bus_volts=mv / 1000 if valid & _VMOT else None,
                          battery_fraction=permille / 1000 if valid & _BATTERY else None)
