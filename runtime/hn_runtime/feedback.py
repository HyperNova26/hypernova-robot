# SPDX-License-Identifier: Apache-2.0
"""HYPER v1 IF-12 feedback boundary. No transport, simulator or policy code."""
import binascii
from dataclasses import dataclass
import struct


ROUND_US = 20_000
_CONTACTOR, _VMOT, _BATTERY = 2, 16, 32  # hn_link.h
_HEADER = struct.Struct("<4B5I2B")
_STATUS = struct.Struct("<III4HIB11s")


def _check(condition, reason):
    if not condition:
        raise ValueError(reason)


@dataclass(frozen=True, slots=True)
class FeedbackSession:
    """Expected identity supplied by the host, never learned from an incoming frame."""

    board: int
    config: int
    host_boot: int
    mcu_boot: int
    generation: int

    def __post_init__(self):
        # 0x83 is a passive observer. Only its separate virtual drive image
        # has an active session, with a pinned SIM-only configuration.
        _check(type(self.board) is int and (self.board in (0x81, 0x82)
                                             or (self.board == 0x84 and self.config == 0x4c335301))
               and all(type(n) is int and 0 < n <= 0xffffffff for n in
                       (self.config, self.host_boot, self.mcu_boot, self.generation)), "invalid IF-12 session")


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
    session: FeedbackSession


def _payload(frame, session, seq, leg=None):
    kind, part, can_id = (0x20, 0, 0x110) if leg is None else (0x21, leg, 0x130 + leg)
    _check(isinstance(frame, bytes) and len(frame) == 64, "invalid IF-12 frame")
    _check(_HEADER.unpack_from(frame) == (1, kind, session.board, 1, session.config, session.host_boot,
                                         session.mcu_boot, session.generation, seq, part, 0),
           "IF-12 session, mode or sequence")
    crc = binascii.crc_hqx(can_id.to_bytes(2, "little") + frame[:62], 0xffff)
    _check(int.from_bytes(frame[62:], "little") == crc, "IF-12 CRC")
    return frame[_HEADER.size:62]


def decode_feedback(frames, seq: int, now: int, *, session: FeedbackSession) -> DeviceFeedback:
    """Decode STATUS and four FB frames from the preceding 20 ms round at tick now (µs)."""
    _check(isinstance(session, FeedbackSession), "invalid IF-12 session")
    _check(type(seq) is int and 2 <= seq <= 0xffffffff and type(now) is int
           and now >= ROUND_US and now % 1000 == 0, "invalid IF-12 tick")
    _check(isinstance(frames, (tuple, list)) and len(frames) == 5, "incomplete IF-12 report")
    stamp = (now - ROUND_US) // 1000
    (status_ms, accepted, applied, valid, flags, mv, permille, faults, rejection,
     reserved) = _STATUS.unpack(_payload(frames[0], session, seq))
    # Absent telemetry is unknown. A known contactor must be closed. E-stop,
    # docking and charging indications all prohibit admission to the gait.
    _check(stamp <= status_ms < now // 1000 and accepted == applied == seq - 1 and
           valid <= 63 and flags == (valid & _CONTACTOR) and permille <= 1000 and
           (not valid & _VMOT or mv > 0) and not faults and not rejection and
           reserved == bytes(11), "invalid IF-12 STATUS")
    axes = []
    for leg, frame in enumerate(frames[1:]):
        fb = _payload(frame, session, seq, leg)
        _check(struct.unpack_from("<I", fb)[0] == stamp and fb[34:] == b"\x07\x00", "stale IF-12 FB")
        for q, dq, tau, _, error in struct.iter_unpack("<hhhhH", fb[4:34]):
            _check(not error, "IF-12 motor fault")
            axes.append((q / 1000, dq / 1000, tau / 1000))
    return DeviceFeedback(stamp, status_ms, applied, *zip(*axes),
                          bus_volts=mv / 1000 if valid & _VMOT else None,
                          battery_fraction=permille / 1000 if valid & _BATTERY else None, session=session)
