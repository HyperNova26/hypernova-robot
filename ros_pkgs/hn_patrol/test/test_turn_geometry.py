# SPDX-License-Identifier: Apache-2.0
"""Compare signed turn progress, road geometry and braking boundaries."""
from copy import deepcopy
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

import turn_comparison as probe
from turn_geometry import describe
from turn_probe import TICKS, turn_window


def recording(sign=1):
    n = 38
    result = dict(step_count=n, phases=[
        dict(step=0, phase="INSPECT", goal="W2"),
        dict(step=2, phase="NAV", goal="HOME"),
        dict(step=35, phase="VERIFY", goal="HOME")])
    # The actual GOAL starts offset from the approved segment. An initial
    # short connector and a repeated vertex precede the lookahead crossing.
    path = [[1., 2.], [1., 2.+sign*.05], [1., 2.+sign*.05], [-3., 2.+sign*.05]]
    mission = dict(segments=[dict(name="HOME", path=[[1., 2.], [3., 2.]])],
                   events=[dict(kind="GOAL", detail=dict(goal=dict(name="W2", path=[]))),
                           dict(kind="GOAL", detail=dict(goal=dict(name="HOME", path=path)))])
    cmd = np.zeros((n, 3))
    cmd[2, 0] = .1  # NAV entered after this integration. Skip it and two idle ticks.
    cmd[5:33, 2] = sign*.92
    cmd[8:10] = 0
    cmd[33:, 0] = .45
    xy = np.tile([1., 2., .4], (n, 1))
    xy[5:10, 0] += .3
    xy[10:33, 0] += .1
    xy[33:, 0] += 1.5  # Translation must stay outside the measured spin.
    yaw = np.zeros(n)
    yaw[5:33] = sign * np.linspace(.125, 3.5, 28)  # Cross the ±π branch.
    quat = np.zeros((n, 4))
    quat[:, 0], quat[:, 3] = np.cos(yaw/2), np.sin(yaw/2)
    a = dict(xyz=xy, quat=quat, command=cmd, foot_contacts=100 + np.arange(n)*2)
    return result, a, mission


@pytest.mark.parametrize("sign,direction", [(1, "CCW"), (-1, "CW")])
def test_signed_bearing_and_measured_yaw_across_pi(sign, direction):
    row = describe(*recording(sign))
    json.dumps(row, allow_nan=False)
    assert (row["start_step"], row["end_step"], row["translation_step"]) == (5, 32, 33)
    assert row["forward_handoff"] and row["outcome"] == "FORWARD"
    assert row["direction"] == direction and row["command_rad_s"] == sign*.92
    assert row["requested_rad_s"] == row["command_rad_s"]
    assert row["duration_s"] == 28/50 and row["stationary_ticks"] == 2
    assert row["opposite_ticks"] == 0
    offset = math.asin(.05/.65)
    assert row["estimated_bearing_error_rad"] == pytest.approx(sign*(math.pi-offset))
    assert row["distance_to_pi_rad"] == pytest.approx(offset)
    assert math.dist(row["initial_xy"], row["lookahead_xy"]) == pytest.approx(.65)
    assert row["yaw_change_rad"] == pytest.approx(sign*3.5)
    assert row["max_drift_m"] == pytest.approx(.3)
    assert row["net_drift_m"] == pytest.approx(.1)
    assert row["mean_foot_contacts"] == 2
    assert row["first_half_s"] == pytest.approx(dict(
        duration_s=.5, yaw_change_rad=sign*3.125, mean_foot_contacts=2.))


def test_ramp_preserves_request_and_measures_from_first_applied_tick():
    result, trace, mission = recording()
    trace["turn_request"] = trace["command"].copy()
    trace["command"][5, 2] /= 25
    row = describe(result, trace, mission)
    assert row["start_step"] == 5 and row["command_rad_s"] == .92/25
    assert row["requested_rad_s"] == .92


def test_held_pose_is_included_but_no_recovery_motion_or_idle_tail():
    result, trace, mission = recording(-1)
    result["phases"][-1].update(step=11, phase="HELD")
    trace["command"][11, 2] = .92
    trace["foot_contacts"][11:] += 2
    row = describe(result, trace, mission)
    assert row["outcome"] == "HELD" and row["end_step"] == 11
    assert row["translation_step"] is None and not row["forward_handoff"]
    assert row["duration_s"] == row["first_half_s"]["duration_s"] == 7/50
    assert row["direction"] == "CW" and row["opposite_ticks"] == 1
    assert row["yaw_change_rad"] == pytest.approx(-.875)
    assert row["mean_foot_contacts"] == pytest.approx(16/7)


def test_short_path_and_lateral_handoff():
    result, trace, mission = recording()
    mission["events"][-1]["detail"]["goal"]["path"] = [[1., 2.], [.7, 2.]]
    trace["command"][33] = [0., .1, .2]
    row = describe(result, trace, mission)
    assert row["lookahead_xy"] == [.7, 2.] and row["distance_to_pi_rad"] == 0
    assert row["outcome"] == "TRANSLATION" and not row["forward_handoff"]


@pytest.mark.parametrize("case", ["before_home", "idle", "direct", "held_before_command"])
def test_no_initial_spin(case):
    result, trace, _ = recording()
    if case == "before_home":
        result["phases"] = result["phases"][:1]
    elif case == "idle":
        trace["command"][3:] = 0.
    elif case == "direct":
        trace["command"][5, 0] = .1
    else:
        result["phases"][-1].update(step=4, phase="HELD")
    assert describe(result, trace, {}) is None


@pytest.mark.parametrize("case", ["missing", "path", "pose", "contact", "step", "command"])
def test_bad_evidence_is_not_reported_as_absent(case):
    result, trace, mission = recording()
    if case == "missing":
        mission["events"].pop()
    elif case == "path":
        mission["events"][-1]["detail"]["goal"]["path"] = [[1., 2.]]
    elif case == "pose":
        trace["quat"][4] = 0
    elif case == "contact":
        trace["foot_contacts"][9] = 0
    elif case == "step":
        result["phases"][-1]["step"] = 2
    else:
        trace["command"][6, 2] = float("nan")
    with pytest.raises(ValueError):
        describe(result, trace, mission)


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


@pytest.mark.parametrize("bad", [None, "recovery", "repeated", "motion", "blend", "unwatched", "expired",
                                 "phase", "partial", "other", "nan"])
def test_only_continuous_in_place_return_turn_is_eligible(bad):
    k = TICKS + 2
    r = dict(case="library", passed=False, last_reason="NO_PROGRESS", held_step=k,
             phases=[dict(phase="NAV", goal="HOME", step=1), dict(phase="HELD", step=k)])
    a = dict(policy_input=np.zeros((k+3, 3)), stand_blend=np.zeros(k+3), lease_watched=np.ones(k+3, bool),
             lease_latched=np.zeros(k+3, bool))
    a["policy_input"][3:k+1, 2] = -.92
    if bad == "recovery":
        a["policy_input"][k+2, 2] = .1
    elif bad == "repeated":
        a["policy_input"][k, 2] = -.5
    elif bad == "motion":
        a["policy_input"][5, 0] = .05
    elif bad == "blend":
        a["stand_blend"][3] = .04
    elif bad == "unwatched":
        a["lease_watched"][3] = False
    elif bad == "expired":
        a["lease_latched"][k] = True
    elif bad == "phase":
        r["phases"][0]["goal"] = "W2"
    elif bad == "partial":
        r["phases"][0]["step"] = 3
    elif bad == "other":
        r["last_reason"] = "MOTION_LEASE_EXPIRED"
    elif bad == "nan":
        a["policy_input"][9, 2] = np.nan
    a["command"] = a["policy_input"].copy()
    if bad is None:
        assert turn_window(r, a) == (3, -.92)
    else:
        with pytest.raises(ValueError):
            turn_window(r, a)
