# SPDX-License-Identifier: Apache-2.0
"""Exercise the host ports without a bridge process, MuJoCo, ROS or a gait plugin."""
import binascii
from dataclasses import replace
import struct

import numpy as np
import pytest

from hn_runtime.feedback import FeedbackSession, decode_feedback
from hn_runtime.observation import ObservationSource, SensorSample


SESSION = FeedbackSession(board=0x81, config=0x50434201, host_boot=7, mcu_boot=11, generation=5)


def packets(seq=2, session=SESSION):
    """Independent fixture. The first completed round was sampled at 300 ms."""
    stamp = 300 + (seq - 2) * 20

    def frame(kind, part, identifier, payload):
        header = struct.pack("<4B5I2B", 1, kind, session.board, 1, session.config, session.host_boot,
                             session.mcu_boot, session.generation, seq, part, 0)
        crc = binascii.crc_hqx(struct.pack("<H", identifier) + header + payload, 0xffff)
        return header + payload + struct.pack("<H", crc)

    frames = [frame(0x20, 0, 0x110, struct.pack("<III24x", stamp + 1, seq - 1, seq - 1))]
    for leg in range(4):
        axes = b"".join(struct.pack("<hhhhH", (0, 800, -1500)[i % 3] + i, -i, 100, 350, 0)
                        for i in range(leg * 3, leg * 3 + 3))
        frames.append(frame(0x21, leg, 0x130 + leg, struct.pack("<I30sBB", stamp, axes, 7, 0)))
    return frames


@pytest.mark.parametrize("change", [
    dict(board=0x82, config=0x52370001), dict(config=0x50434202),
    dict(host_boot=8), dict(mcu_boot=12), dict(generation=6),
])
def test_crc_correct_frames_must_match_the_supplied_session(change):
    with pytest.raises(ValueError, match="IF-12 session"):
        decode_feedback(packets(), 2, 320000, session=replace(SESSION, **change))


@pytest.mark.parametrize("change", [
    dict(board=1), dict(host_boot=True), dict(mcu_boot=0), dict(generation=2**32),
])
def test_invalid_session_fails_before_io(change):
    with pytest.raises(ValueError, match="invalid IF-12 session"):
        replace(SESSION, **change)


def test_active_l3_profile_is_separate_from_passive_observer_and_r7():
    l3 = replace(SESSION, board=0x84, config=0x4c335301)
    frames = packets(session=l3)
    assert decode_feedback(frames, 2, 320000, session=l3).session == l3
    with pytest.raises(ValueError, match="IF-12 session"):
        decode_feedback(frames, 2, 320000, session=replace(SESSION, board=0x82, config=0x52370001))
    for code, config in ((0x83, 0x4c330001), (0x84, 0x4c330001), (0x84, 0x52370001)):
        with pytest.raises(ValueError, match="invalid IF-12 session"):
            replace(SESSION, board=code, config=config)


def test_wire_decoder_requires_complete_binary_frames():
    frames = packets()
    for last in (frames[-1][:63], frames[-1].hex(), bytes(64)):
        with pytest.raises(ValueError):
            decode_feedback([*frames[:-1], last], 2, 320000, session=SESSION)


class Sensors:
    def reset(self):
        self.calls = 0
        self.terrain = np.zeros(187)
        self.angular = np.array([.1, .2, .3])

    def read(self, now_us):
        self.calls += 1
        return SensorSample(now_us, np.eye(3), np.ones(3), self.angular, .32,
                            self.terrain, int(self.calls == 1))


def test_sensor_port_uses_only_decoded_feedback_and_owns_the_observation():
    port = Sensors()
    source = ObservationSource(port, start_us=300000)
    feedback = decode_feedback(packets(), 2, 320000, session=SESSION)
    state = source.observe(feedback, 2)
    assert source.stamps == dict(joint_ms=300, body_ms=320, scan_ms=320)
    assert feedback.tau == (.1,) * 12
    q = np.arange(12).reshape(4, 3) + [0, 800, -1500]
    np.testing.assert_array_equal(state["joint_pos"], q.T.flatten() / 1000)
    port.terrain[:] = np.nan
    port.angular[:] = np.nan
    np.testing.assert_array_equal(state["height_scan"], np.zeros(187))
    np.testing.assert_array_equal(state["base_ang_vel_b"], [.1, .2, .3])
    with pytest.raises(ValueError, match="stale joint"):
        source.observe(feedback, 3)
    assert port.calls == 1 and not source.stamps and source.observed_ms is None
    fresh = decode_feedback(packets(3), 3, 340000, session=SESSION)
    with pytest.raises(ValueError, match="requires reset"):
        source.observe(fresh, 3)
    source.reset()
    source.observe(fresh, 3)
    assert source.stamps["scan_ms"] == 340
    with pytest.raises(ValueError, match="stale joint"):
        source.observe({"if12": packets(4)}, 4)
    assert port.calls == 1 and not source.stamps


@pytest.mark.parametrize("slot", range(12))
@pytest.mark.parametrize("field,invalid", [("q", 5.), ("dq", -31.), ("tau", 25.)])
def test_measurement_outside_model_blocks_sensor_and_inference(slot, field, invalid):
    port = Sensors()
    source = ObservationSource(port, start_us=300000)
    feedback = decode_feedback(packets(), 2, 320000, session=SESSION)
    values = list(getattr(feedback, field))
    values[slot] = invalid
    with pytest.raises(ValueError, match="implausible joint measurement"):
        source.observe(replace(feedback, **{field: tuple(values)}), 2)
    with pytest.raises(ValueError, match="requires reset"):
        source.observe(feedback, 2)
    assert not port.calls and not source.stamps


def test_tracking_error_is_distinct_from_a_physically_implausible_sample():
    feedback = decode_feedback(packets(), 2, 320000, session=SESSION)
    source = ObservationSource(Sensors(), start_us=300000)
    # FL hip exceeds the command envelope but lies within the upstream model.
    tracking = replace(feedback, q=(.537, *feedback.q[1:]))
    assert source.observe(tracking, 2)["joint_pos"][0] == .537
    # A zeroed decoder on any calf is outside the model despite fitting int16.
    for slot in (2, 5, 8, 11):
        q = list(feedback.q)
        q[slot] = 0.
        with pytest.raises(ValueError, match="implausible joint measurement"):
            source.check_feedback(replace(feedback, q=tuple(q)), 2)


@pytest.mark.parametrize("start,end,valid", [
    (-.95, .95, False), (.95, -.95, False),
    (0., .601, True), (.601, 0., True), (0., .602, False), (-.602, 0., False),
])
def test_motion_bound_includes_both_position_rounding_errors(start, end, valid):
    port = Sensors()
    source = ObservationSource(port, start_us=300000)
    first = decode_feedback(packets(), 2, 320000, session=SESSION)
    second = decode_feedback(packets(3), 3, 340000, session=SESSION)
    # A late STATUS must not buy extra motion time. A policy reset clears
    # the terrain and controller but does not constitute a fresh MCU boot.
    source.check_feedback(replace(first, q=(start, *first.q[1:])), 2)
    source.reset()
    second = replace(second, q=(end, *second.q[1:]), status_ms=339)
    if valid:
        assert source.observe(second, 3)["joint_pos"][0] == end
    else:
        with pytest.raises(ValueError, match="implausible joint displacement"):
            source.observe(second, 3)
        assert not port.calls


def test_cold_boot_requires_new_source_and_never_inherits_old_device_pose():
    source = ObservationSource(Sensors(), start_us=300000)
    prior = decode_feedback(packets(), 2, 320000, session=SESSION)
    source.observe(replace(prior, q=(-.95, *prior.q[1:])), 2)
    changed = replace(SESSION, mcu_boot=SESSION.mcu_boot + 1)
    sample = replace(decode_feedback(packets(3), 3, 340000, session=SESSION),
                     q=(.95, *prior.q[1:]), session=changed)
    source.reset()
    with pytest.raises(ValueError, match="stale joint observation"):
        source.observe(sample, 3)
    fresh = ObservationSource(Sensors(), start_us=300000)
    assert fresh.observe(sample, 3)["joint_pos"][0] == .95
