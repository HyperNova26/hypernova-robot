# SPDX-License-Identifier: Apache-2.0
"""Small offline SIM traces for the HOME turn measurement."""
import json
import math

import numpy as np
import pytest

from turn_geometry import describe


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
