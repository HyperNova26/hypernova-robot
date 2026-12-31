# SPDX-License-Identifier: Apache-2.0
"""Distinguish missing packets, valid error responses and invalid telemetry."""
import binascii
import struct

import pytest

from m23_motor import _crc
from m31_audit import _delivery, _withdrawal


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
