# SPDX-License-Identifier: Apache-2.0
"""Exercise the policy sensor path using synthetic R7 frames and a clocked LiDAR."""
import binascii
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import robot_world
from robot_world import PERIOD, START, World
from policy_observation import Observations


def frame(seq, payload, leg=None):
    kind, part, bus = (0x20, 0, 0x110) if leg is None else (0x21, leg, 0x130 + leg)
    header = struct.pack("<4B5I2B", 1, kind, 0x82, 1, 0x52370001, 123, 456, 1, seq, part, 0)
    crc = binascii.crc_hqx(struct.pack("<H", bus) + header + payload, 0xffff)
    return (header + payload + struct.pack("<H", crc)).hex()


def feedback(seq, *, error=0, mask=7, offset=0):
    previous = seq - 1
    stamp = (START + (previous - 1) * PERIOD) // 1000
    frames = [frame(seq, struct.pack("<III24x", stamp, previous, previous))]
    q = [(0, 800, -1500)[i % 3] + i for i in range(12)]
    for leg in range(4):
        axes = b"".join(struct.pack("<hhhhH", q[i], -i, 0, 320, error)
                        for i in range(3 * leg, 3 * leg + 3))
        frames.append(frame(seq, struct.pack("<I30sBB", stamp + offset, axes, mask, 0), leg))
    return dict(ok=True, valid=True, sample_ms=stamp, applied=previous, accepted=previous,
                confirmed=previous, faults=0, rejection=0, stop=0, sent=4095, answered=4095,
                brake_sent=0, brake_answered=0, brake_failed=0, failed_slot=255, detail=0,
                q=[v / 1000 for v in q], dq=[-i / 1000 for i in range(12)],
                tau=[0] * 12, if12=frames)


class Memory:
    def __init__(self, io):
        self.ticks = 0
        self.cells = np.zeros(187)
        self.missing = False

    def update(self, xy, yaw, feet, scan):
        if self.ticks % 5 in (0, 3) and not self.missing:
            self.cells += scan()[0, 2]
        self.ticks += 1
        return self.cells.copy()


def at(world, seq):
    world.now = START + (seq - 1) * PERIOD
    world.data.time = (world.now - START) / 1e6
    return feedback(seq)


@pytest.fixture
def world(monkeypatch):
    # The integrated SIM adapter runs here without the staged gait checkout,
    # firmware build or campus terrain.
    monkeypatch.setattr(robot_world.mj, "mj_forward", lambda model, data: None)
    points = np.full((915, 3), np.inf)
    points[0] = [0., .3, 1.]
    lidar = SimpleNamespace(
        HeightfieldRaycaster=SimpleNamespace(from_mujoco=lambda m, d: None),
        LidarSensor=lambda *args: SimpleNamespace(scan=lambda p, r: points),
        LidarMemoryHeightMap=Memory)
    monkeypatch.setitem(sys.modules, "lidar_memory", lidar)
    w = World.__new__(World)
    w.model, w.trunk, w.feet, w.points = None, 0, [1, 2, 3, 4], points
    w.io = SimpleNamespace(schema=2, raw={"robot": {"hardware_revision": "v1"}},
                           hs_shape=(17, 11), policy_dt=.02, lidar={"scan_period_s": .05},
                           urdf="test.urdf", joints=tuple(f"{leg}_{axis}_joint"
                               for axis in ("hip", "thigh", "calf") for leg in ("FL", "FR", "RL", "RR")))
    w.data = SimpleNamespace(xpos=np.zeros((5, 3)), xmat=np.eye(3).reshape(1, 9),
                             qvel=np.arange(18, dtype=float))
    w.data.xpos[0, 2] = .33
    return w


def test_body_frame_axis_order_and_original_acquisition_times(world):
    obs = Observations(Path(), world)
    world.data.xmat[0] = [0, -1, 0, 1, 0, 0, 0, 0, 1]
    for seq, scan in enumerate((1020, 1020, 1020, 1080, 1080, 1120, 1120), 2):
        state = obs.sample(at(world, seq), seq)
        now = world.now // 1000
        assert obs.stamps == dict(joint_ms=now - 20, body_ms=now, scan_ms=scan)
        assert obs.observed_ms == min(scan, now - 20)
        assert np.array_equal(state["base_lin_vel_b"], [1., 0., 2.])
        assert np.array_equal(state["base_ang_vel_b"], [3., 4., 5.])
        assert np.array_equal(state["projected_gravity_b"], [0., 0., -1.])
        assert np.array_equal(state["base_pos_z"], [.33])
        assert np.array_equal(state["height_scan"], np.full(187, world.lidar.count))
        order = np.array([0, 3, 6, 9, 1, 4, 7, 10, 2, 5, 8, 11])
        assert np.array_equal(state["joint_pos"], (np.repeat([0, 800, -1500], 4) + order) / 1000)
        assert np.array_equal(state["joint_vel"], -order / 1000)
    obs.reset()
    assert not obs.stamps and obs.observed_ms is None
    state = obs.sample(at(world, 9), 9)
    assert obs.stamps["scan_ms"] == 1160 and np.all(state["height_scan"] == 1)


@pytest.mark.parametrize("change", [
    dict(valid=False), dict(ok=1), dict(stop=1), dict(faults=1), dict(sample_ms=999),
    dict(sample_ms=1040), dict(accepted=2), dict(applied=True), dict(confirmed=0),
    dict(answered=4094), dict(sent=4094), dict(failed_slot=1), dict(rejection=1),
    dict(q=[0.] * 12), dict(dq=[0.] * 11), dict(tau=[False] * 12), dict(q=[np.nan] * 12),
    dict(if12=feedback(3)["if12"]), dict(if12=feedback(2)["if12"][:-1]),
    dict(if12=feedback(2, error=1)["if12"]), dict(if12=feedback(2, offset=-1)["if12"]),
    dict(if12=feedback(2, mask=3)["if12"]),
])
def test_only_complete_matching_feedback_reaches_sensors(world, change):
    obs = Observations(Path(), world)
    with pytest.raises(ValueError):
        obs.sample(at(world, 2) | change, 2)
    assert world.lidar.count == 0 and not obs.stamps


@pytest.mark.parametrize("fault", ["layout", "crc", "leg", "clock", "repeat", "gap", "bootstrap"])
def test_sequence_and_axis_faults(world, fault):
    if fault == "layout":
        world.io.joints = world.io.joints[::-1]
        with pytest.raises(ValueError):
            Observations(Path(), world)
        return
    obs = Observations(Path(), world)
    obs.sample(at(world, 2), 2)
    seq = {"repeat": 2, "gap": 4, "bootstrap": 1}.get(fault, 3)
    report = at(world, seq)
    if fault == "crc":
        data = bytearray.fromhex(report["if12"][2])
        data[-1] ^= 1
        report["if12"][2] = data.hex()
    elif fault == "leg":
        report["if12"][1:3] = report["if12"][2:0:-1]
    elif fault == "clock":
        world.data.time -= .02
    with pytest.raises(ValueError):
        obs.sample(report, seq)
    assert obs.observed_ms is None and not obs.stamps


@pytest.mark.parametrize("fault", ["missing", "ray", "blind", "nan", "shape", "gravity", "body"])
def test_sensor_faults_block_inference_until_reset(world, fault):
    obs = Observations(Path(), world)
    if fault == "missing":
        world.memory.missing = True
    elif fault == "ray":
        world.points[1, 0] = np.nan
    elif fault == "blind":
        world.points.fill(np.inf)
    elif fault == "nan":
        world.memory.cells[1] = np.nan
    elif fault == "shape":
        world.memory.cells = np.zeros(186)
    elif fault == "gravity":
        world.data.xmat[0, 8] = 2.
    else:
        world.data.qvel[0] = np.inf
    with np.errstate(invalid="ignore"), pytest.raises(ValueError):
        obs.sample(at(world, 2), 2)
    with pytest.raises(ValueError, match="requires reset"):
        obs.sample(at(world, 3), 3)
    assert obs.observed_ms is None and not obs.stamps
