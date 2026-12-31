# SPDX-License-Identifier: Apache-2.0
"""Offline turn comparison boundaries, signed progress and clone consistency."""
from copy import deepcopy
import math
from types import SimpleNamespace

import numpy as np
import pytest

import turn_comparison as probe


class Model:
    def __init__(self, direction=1):
        self.direction = direction
        self.yaw = 2.99
        self.fault = ""
        self.self_contacts = 3
        self.pos = np.zeros(3)
        self.data = SimpleNamespace(qpos=np.zeros(7))
        self.rotation = np.eye(3)
        self.audit = SimpleNamespace(substeps=80, observed={"soft": SimpleNamespace(steps=8)})

    def step(self, cmd):
        self.yaw = math.remainder(self.yaw+self.direction*cmd[2]/50, math.tau)
        self.audit.substeps += 16
        self.audit.observed["soft"].steps += 4
        return dict(joint_pos=np.zeros(12), joint_vel=np.zeros(12))


@pytest.fixture
def baseline(monkeypatch):
    monkeypatch.setattr(probe, "clone_gait", deepcopy)
    monkeypatch.setattr(probe, "support", lambda gait: 5)
    n = probe.DURATION
    return dict(policy_input=np.tile([0., 0., 1.], (n, 1)), xyz=np.zeros((n, 3)), quat=np.zeros((n, 4)),
                q=np.zeros((n, 12)), dq=np.zeros((n, 12)))


@pytest.mark.parametrize("rate,ramped", [(1., False), (1., True), (-1., False), (-1., True)])
def test_wrap_and_branch_local_accounting(baseline, rate, ramped):
    original = Model()
    v = probe.simulate(original, baseline, 0, rate, ramped)
    ticks = len(v["yaw_rad"])
    assert v["reached"] and v["yaw_change_rad"]*rate >= probe.ANGLE_RAD
    assert v["substeps"] == ticks*16 and v["outside_substeps"]["soft"] == ticks*4
    assert v["support_ticks"] == dict(FL_foot=ticks, FR_foot=0, RL_foot=ticks, RR_foot=0)
    assert v["self_contacts"] == 0 and original.audit.substeps == 80
    assert v["replay_prefix_ticks"] == (ticks if rate > 0 and not ramped else 0)


def test_progress_in_opposite_direction_is_not_completion(baseline):
    v = probe.simulate(Model(-1), baseline, 0, 1., False)
    assert not v["reached"] and v["duration_s"] == 9.


def test_a_matching_command_requires_exact_state_and_no_later_resynchronization(baseline):
    baseline["q"][10, 5] = .001
    with pytest.raises(ValueError, match="diverged"):
        probe.simulate(Model(), baseline, 0, 1., False)
    baseline["policy_input"][8] = 0
    assert probe.simulate(Model(), baseline, 0, 1., False)["replay_prefix_ticks"] == 8


def test_force_samples_follow_joint_order_and_are_snapshots(monkeypatch):
    monkeypatch.setattr(probe, "support", lambda gait: 9)
    actuator = np.arange(3, dtype=float)
    gait = SimpleNamespace(v=np.array([2, 1]), data=SimpleNamespace(
        qfrc_actuator=actuator, qfrc_constraint=-actuator, qfrc_passive=0.*actuator, qfrc_bias=actuator*.1))
    first = probe.loads(gait)
    actuator[2] = -4
    second = probe.loads(gait)
    report = probe.summarize_loads([first, second], ["a", "b"])
    assert report["support_ticks"]["RR_foot"] == 2 and report["support_ticks"]["RL_foot"] == 0
    assert report["joints"]["a"]["actuator_mean_nm"] == -1
    assert report["joints"]["a"]["peak_abs_actuator_nm"] == 4
    assert report["joints"]["b"]["constraint_mean_nm"] == -1
    with pytest.raises(ValueError):
        probe.summarize_loads([first], ["only_one"])
    with pytest.raises(ValueError):
        probe.summarize_loads([], ["a", "b"])
