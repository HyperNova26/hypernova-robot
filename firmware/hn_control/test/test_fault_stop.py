# SPDX-License-Identifier: Apache-2.0
"""Power cutoff, motor faults and evidence for partial braking."""
import binascii
import struct

import numpy as np
import pytest

from m23_motor import BRAKE, FOC, UNKNOWN, _crc
from m23_world import START
from m30_audit import targets
from m30_power import check_power
from m31_audit import _delivery, _withdrawal
from m31_partial import cases, verify_modes


def cutoff_trace():
    # Motors still apply their last target through the interval ending at
    # contact opening. Subsequent intervals must contain no drive torque.
    return dict(us=np.array([1000, 2000, 3000, 4000]),
                mode=np.repeat([[FOC], [FOC], [UNKNOWN], [UNKNOWN]], 12, axis=1),
                tau=np.repeat([[1.], [1.], [0.], [0.]], 12, axis=1),
                deliveries=np.array([(900,), (901,)], dtype=[("us", "<i8")]))


def test_contact_ends_last_powered_interval():
    trace = cutoff_trace()
    check_power(trace, 1000, 2000)
    # Missing supply cuts motor torque at the first affected substep.
    trace["mode"][1] = UNKNOWN
    trace["tau"][1] = 0.
    check_power(trace, 1000, 1000)


@pytest.mark.parametrize("damage", [
    "missing_trip", "missing_open", "clock", "traffic", "no_delay", "early",
    "brake_after_cut", "torque_after_cut", "partial", "nan", "no_followup",
])
def test_cutoff_evidence_must_be_complete(damage):
    trace = cutoff_trace()
    if damage == "missing_trip":
        trace["us"][0] += 1
    elif damage == "missing_open":
        trace["us"][1] += 1
    elif damage == "clock":
        trace["us"][-1] = 2000
    elif damage == "traffic":
        trace["deliveries"]["us"][0] = 1000
    elif damage == "no_delay":
        trace["tau"][1] = 0.
    elif damage == "early":
        trace["mode"][1, 0] = UNKNOWN
    elif damage == "brake_after_cut":
        trace["mode"][2, 11] = 0
    elif damage == "torque_after_cut":
        trace["tau"][3, 5] = .001
    elif damage == "partial":
        trace["tau"] = trace["tau"][:, :1]
    elif damage == "nan":
        trace["tau"][1, 0] = np.nan
    elif damage == "no_followup":
        for key in ("us", "mode", "tau"):
            trace[key] = trace[key][:2]
    with pytest.raises(ValueError):
        check_power(trace, 1000, 2000)


@pytest.mark.parametrize("brake", [False, True])
def test_motor_error_needs_a_real_packet_on_each_exchange(brake):
    # Use the simulated peer's encoder, independent of the auditor's CRC code.
    body = struct.pack("<BBB8xbH", 0xfd, 0xee, 1 if brake else 17, 31, 1)
    rx = (body + _crc(body)).hex()
    packet = dict(us=1043, slot=4, tx=b"ab", rx=rx.encode())
    assert _delivery(iter([packet]), 1000, 4, "ab", brake, True) == rx
    for bad in ([], [dict(packet, us=1044)], [dict(packet, slot=7)], [dict(packet, tx=b"ac")],
                [dict(packet, rx=(body + b"\0\0").hex().encode())]):
        with pytest.raises(ValueError):
            _delivery(iter(bad), 1000, 4, "ab", brake, True)
    with pytest.raises(ValueError):
        _delivery(iter([packet]), 1000, 4, "ab", not brake, True)
    with pytest.raises(ValueError):
        _delivery(iter([packet]), 1000, 4, "ab", brake, False)


def _frame(part, payload):
    kind = 0x20 if part is None else 0x21
    bus = 0x110 if part is None else 0x130 + part
    head = struct.pack("<4B5I2B", 1, kind, 0x81, 1, 0x50434201, 123, 456, 1, 4, part or 0, 0)
    crc = binascii.crc_hqx(struct.pack("<H", bus) + head + payload, 0xffff)
    return (head + payload + struct.pack("<H", crc)).hex()


def _report(*, applied=2, valid=0, angle=0, fault=1):
    frames = [_frame(None, struct.pack("<III8xIB11x", 710, 3, applied, 1, 0))]
    for leg in range(4):
        data = bytearray(struct.pack("<I32x", 710))
        if leg == 1:
            struct.pack_into("<h6xH", data, 14, angle, fault)
            data[34] = valid
        frames.append(_frame(leg, data))
    return dict(us=710001, ok=True, valid=False, sample_ms=710, applied=2, faults=1,
                rejection=0, q=[0]*12, dq=[0]*12, tau=[0]*12, if12=frames)


def test_invalid_if12_retains_only_the_reported_motor_fault():
    _withdrawal(_report(), "PCBA", 4, 2, 4)
    _withdrawal(_report(fault=0), "PCBA", 4, 2, None)
    # All of these forged frames have valid CRCs.
    for changed in (dict(applied=3), dict(valid=2), dict(angle=1), dict(fault=0), dict(fault=2)):
        with pytest.raises(ValueError):
            _withdrawal(_report(**changed), "PCBA", 4, 2, 4)
    with pytest.raises(ValueError):
        _withdrawal(_report(), "PCBA", 4, 2, None)


def test_all_axes_and_legs_have_paired_controls():
    spec = list(cases())
    partial = [x for x in spec if x[3] != "support"]
    assert len(set(spec)) == 56 and len(partial) == 40
    assert {x[:-1] for x in partial if x[-1]} == {x[:-1] for x in partial if not x[-1]}
    assert {x[4] for x in partial if x[3] == "motor"} == set(range(12))
    for fault in ("leg", "slot"):
        assert {x[4]//3 for x in partial if x[3] == fault} == set(range(4))


@pytest.mark.parametrize("position,delta", [(1109, 0), (1110, 0), (1111, 2), (1170, 120), (1200, 120)])
def test_reconstructed_relief_does_not_move_the_anchor_or_rear_legs(position, delta):
    neutral = [100, 800, -1500, -100, 800, -1500, 100, 1000, -1500, -100, 1000, -1500]
    measured = neutral.copy()
    measured[1::3] = [position]*4
    for n in (0, 1):
        result = targets(neutral, [0]*12, [0]*12, n, measured)
        assert [x-y for x, y in zip(neutral, result)] == [0, delta*n, 0]*2 + [0]*6


@pytest.mark.parametrize("damage", ["stale", "early", "late", "power", "fake_brake", "gap", "nan"])
def test_last_known_drive_watchdog_is_not_a_brake(damage):
    event = START + 20000
    trace = dict(us=np.array([event, event+1000, event+20000, event+21000]),
                 mode=np.full((4, 12), FOC), tau=np.zeros((4, 12)),
                 deliveries=np.array([(START if i == 0 else event+1000, i) for i in range(12)],
                                     dtype=[("us", "<i8"), ("slot", "u1")]))
    trace["mode"][2:, 1:] = BRAKE
    trace["mode"][3, 0] = UNKNOWN
    assert verify_modes(trace, event, 1, 0) == [20000]
    if damage == "early":
        trace["mode"][2, 0] = UNKNOWN
    elif damage == "late":
        trace["mode"][3, 0] = FOC
    elif damage == "power":
        trace["tau"][3, 0] = .001
    elif damage == "stale":
        trace["deliveries"][0]["us"] = event
    elif damage == "fake_brake":
        trace["mode"][3, 0] = BRAKE
    elif damage == "gap":
        trace["us"][2] -= 1
    else:
        trace["tau"][3, 0] = np.nan
    with pytest.raises(ValueError):
        verify_modes(trace, event, 1, 0)
