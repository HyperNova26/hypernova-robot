# SPDX-License-Identifier: Apache-2.0
"""GO peer commands, simulated motor response and physical stop evidence."""
import struct

import numpy as np
import pytest

from motor_peer import Motors


# M22 thigh vectors, mirrored axes with identical output-side commands.
LEFT = bytes.fromhex("feee11800080ffd41900001e030f0015da")
RIGHT = bytes.fromhex("feee1180ff80002ce6ffff1e030f004b5e")
ZERO = np.zeros(12)


def seal(body):
    crc = 0
    for b in body:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return body + crc.to_bytes(2, "little")


def command(identifier, mode=1):
    return seal(bytes([0xfe, 0xee, mode << 4 | identifier]) + bytes(12))


def test_rotor_to_joint_pd_and_actual_feedback():
    m = Motors()
    m.accept(1, LEFT, 100)
    m.accept(4, RIGHT, 100)
    position = (6612 * 6.28318 / 32768 - .002) / 6.33
    speed = -128 * 6.28318 / 256 / 6.33
    assert m.target[[1, 4]] == pytest.approx([position, position])
    q, dq = ZERO + .1, ZERO - .25
    tau = m.torques(q, dq, 101)
    expected = 3.165 + 24.98045484375 * (position - .1) + .469557421875 * (speed + .25)
    assert tau[[1, 4]] == pytest.approx([expected, expected])
    assert np.count_nonzero(tau) == 2
    # Field values encode the measurement (.1, -.25, 1.5), not setpoints.
    assert m.feedback(1, .1, -.25, 1.5, 102).hex() == "fdee113d00c0fff00c00001f00007af9"
    assert m.feedback(4, .1, -.25, 1.5, 102).hex() == "fdee11c3ff400010f3ffff1f00000485"


@pytest.mark.parametrize("slot", range(12))
def test_slot_calibration_and_error_feedback(slot):
    m = Motors()
    leg, axis = divmod(slot, 3)
    m.accept(slot, command(axis), 0)
    assert m.target[slot] == pytest.approx(-(axis + 1) / 6330)
    data = m.feedback(slot, .23, -1., 3.165, 43, error=4)
    assert seal(data[:-2]) == data
    tag, effort, speed, position, temp, fault = struct.unpack_from("<BhhibH", data, 2)
    assert (data[:2], tag, temp, fault) == (b"\xfd\xee", 16 + axis, 30 + axis, 4)
    sign = 1 if leg in (0, 2) else -1
    assert effort == 128 * sign
    assert speed * 6.28318 / 256 == pytest.approx(-sign * 6.33, abs=.01228)
    assert position * 6.28318 / 32768 == pytest.approx(sign * (.23 * 6.33 + .001 * (axis + 1)), abs=.000096)
    assert m.modes(43)[slot] == -1


@pytest.mark.parametrize("v", [-60., -30., -15., 0., 15., 30., 60.])
def test_speed_dependent_effort(v):
    m = Motors()
    m.accept(1, LEFT, 0)
    factor = max(-1., min(1., v / 30))
    assert m.torques(ZERO - 2., ZERO + v, 0)[1] == pytest.approx(min(23.7, 23.7 * (1 - factor)))
    assert m.torques(ZERO + 2., ZERO + v, 1)[1] == pytest.approx(max(-23.7, 23.7 * (-1 - factor)))


def test_independent_expiry_and_persistent_passive_brake():
    m = Motors(watchdog_us=41000, brake_kd=2.)
    assert np.all(m.modes(0) == -1) and np.all(np.isnan(m.target))
    assert not np.any(m.torques(ZERO, ZERO + 1, 0))
    with pytest.raises(ValueError):
        m.feedback(0, 0., 0., 0., 0)
    m.accept(1, LEFT, 0)
    m.accept(4, RIGHT, 100)
    m.accept(7, LEFT, 100)
    m.accept(7, command(1, 0), 300)
    assert m.modes(40999)[1] == 1
    assert m.modes(41000)[[1, 4, 7]].tolist() == [-1, 1, 0]
    assert m.torques(ZERO, ZERO + 3, 41000)[1] == 0
    assert m.feedback(7, .2, 3., -6., 41001)[2] == 1
    assert m.torques(ZERO, ZERO - 3, 5000000)[7] == 6.
    assert m.torques(ZERO + .7, ZERO, 5000000)[7] == 0.
    assert np.all(np.isnan(m.target))


def test_bad_wire_does_not_install_or_renew():
    m = Motors()
    m.accept(1, LEFT, 0)
    before = m.target[1]
    for bit in range(136):
        corrupted = bytearray(LEFT)
        corrupted[bit // 8] ^= 1 << (bit % 8)
        with pytest.raises(ValueError):
            m.accept(1, bytes(corrupted), 30000)
    for frame in (LEFT[1:], LEFT + b"x", command(0), command(15), command(1, 2), command(1, 8),
                  seal(b"\xfd" + LEFT[1:-2]), seal(b"\xfe\xee\x01" + LEFT[3:-2])):
        with pytest.raises(ValueError):
            m.accept(1, frame, 39999)
    assert m.target[1] == before
    with pytest.raises(ValueError):
        m.feedback(1, .1, .2, .3, 40000)
    assert m.modes(40000)[1] == -1
    assert np.all(m.torques(ZERO, ZERO, 40000) == 0.)


def test_reject_clock_reversal_and_inexact_measurements():
    m = Motors()
    m.accept(1, LEFT, 42)
    for slot in (-1, 12, True):
        with pytest.raises(ValueError):
            m.accept(slot, LEFT, 42)
    for bad in (np.inf, -np.inf, np.nan, 32.768, -32.769, True):
        for column in range(3):
            measured = [0., 0., 0.]
            measured[column] = bad
            with pytest.raises(ValueError):
                m.feedback(1, *measured, 42)
    # 32.767 rad/s fits IF-12 before quantization. Its closest GO tick does not.
    with pytest.raises(ValueError, match="quantized"):
        m.feedback(1, 0., 32.767, 0., 42)
    for state in (ZERO[:11], ZERO.reshape(3, 4), ZERO + np.nan):
        with pytest.raises(ValueError):
            m.torques(state, ZERO, 42)
    with pytest.raises(ValueError):
        m.torques(ZERO, ZERO, 41)
    assert m.modes(42)[1] == -1


def evaluate(n, modify=None):
    # Keep standalone wire-vector tests independent of the physics environment.
    from hn_policy.session import NOMINAL
    from motor_audit import metrics
    from robot_world import START, STEP

    q = np.tile(NOMINAL, (n, 1))
    pose = np.zeros((n, 7))
    pose[:, 2:4] = [.31, 1.]
    trace = dict(us=START + STEP * np.arange(1, n + 1), q=q, dq=np.zeros_like(q),
                 tau=np.zeros_like(q), mode=np.ones_like(q), feet=np.full(n, 15),
                 pose=pose, body_v=np.zeros((n, 6)), internal=np.zeros(n, bool),
                 trunk_contact=np.zeros(n, bool))
    if modify:
        modify(trace)
    return metrics(trace, START + STEP, [(START, np.array(NOMINAL))])


def test_half_second_is_401_samples_and_later_motion_resets_it():
    assert evaluate(400)["quiet_s"] is None
    assert evaluate(401)["quiet_s"] == .5
    assert evaluate(401)["supported_stop"]
    assert evaluate(802, lambda a: a["dq"].__setitem__((410, 11), .021))["quiet_s"] is None


@pytest.mark.parametrize("key,index,value", [
    ("body_v", (0, 0), .02), ("body_v", (0, 5), -.05), ("dq", (0, 5), -.02001),
])
def test_joint_and_body_criteria_are_simultaneous(key, index, value):
    def change(trace):
        trace[key][index] = value
    assert not evaluate(401, change)["supported_stop"]


@pytest.mark.parametrize("key,index,value", [
    ("feet", -1, 0), ("feet", 0, 7), ("internal", 1, True), ("trunk_contact", 1, True),
    ("body_v", (0, 2), .02), ("body_v", (0, 3), -.05), ("body_v", (0, 4), .05),
    ("q", (1, 11), -.89),
])
def test_quiet_is_insufficient_when_support_or_limits_failed(key, index, value):
    def change(trace):
        trace[key][index] = value
    result = evaluate(401, change)
    assert result["quiet_s"] == .5 and not result["supported_stop"]


def test_displacement_and_path_remain_distinct():
    def reverse(trace):
        trace["pose"][1, 0] = .05
    result = evaluate(401, reverse)
    assert result["residual_path_m"] == .1
    assert result["max_excursion_m"] == .05
    assert result["final_offset_m"] == 0.


def test_no_silent_gap_in_the_dwell():
    def skip(trace):
        trace["us"][50] += 1
    with pytest.raises(ValueError, match="observation gap"):
        evaluate(401, skip)


@pytest.mark.parametrize("key,index", [("q", (300, 11)), ("dq", (0, 0)), ("body_v", (21, 2)), ("pose", (3, 0))])
def test_corrupt_sample_invalidates_offline_evidence(key, index):
    with pytest.raises(ValueError, match="invalid observation vector"):
        evaluate(900, lambda a: a[key].__setitem__(index, np.nan))
