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


def packets(seq=2):
    """Independent PCBA fixture. The first completed round was sampled at 300 ms."""
    stamp = 300 + (seq - 2) * 20

    def frame(kind, part, identifier, payload):
        header = struct.pack("<4B5I2B", 1, kind, 0x81, 1, 0x50434201, 7, 11, 5, seq, part, 0)
        crc = binascii.crc_hqx(struct.pack("<H", identifier) + header + payload, 0xffff)
        return header + payload + struct.pack("<H", crc)

    frames = [frame(0x20, 0, 0x110, struct.pack("<III24x", stamp + 1, seq - 1, seq - 1))]
    for leg in range(4):
        axes = b"".join(struct.pack("<hhhhH", i, -i, 100, 350, 0) for i in range(leg * 3, leg * 3 + 3))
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
    np.testing.assert_array_equal(state["joint_pos"], np.arange(12).reshape(4, 3).T.flatten() / 1000)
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
