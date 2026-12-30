# SPDX-License-Identifier: Apache-2.0
"""Synthetic, offline tests of M10/M11 route evidence. No ROS or MuJoCo."""
import hashlib
import json

import numpy as np
import pytest

from long_audit import audit_route
from library_replay import check_trace


def test_library_case_cannot_substitute_a_short_approved_patrol(evidence):
    result, trace, mission = evidence
    result["case"] = "library"
    with pytest.raises(ValueError, match="library itinerary"):
        audit_route(result, trace, mission)


@pytest.mark.parametrize("key", ["t", "q", "policy_input", "quat", "target"])
def test_library_replay_requires_unbroken_clock_and_valid_inputs(key):
    result = dict(step_count=2, applied_v01_checked=12, case="library", comparison=True, policy=4999)
    trace = dict(t=np.array([.22, .24]), xyz=np.zeros((2, 3)), policy_input=np.zeros((2, 3)),
                 quat=np.ones((2, 4)), **{k: np.ones((2, 12)) for k in ("q", "dq", "raw", "target")})
    assert check_trace(result, trace) == 10
    if key == "t":
        trace["t"] += .02
    else:
        trace[key][0, 0] = np.nan
    with pytest.raises(ValueError):
        check_trace(result, trace)


@pytest.mark.parametrize("change", [dict(radius=.5), dict(inspect=False)])
def test_library_case_rejects_relaxed_visit_criteria(evidence, change):
    result, trace, mission = evidence
    result["case"] = "library"
    mission["segments"][1].update(change)
    sign(result, mission)
    with pytest.raises(ValueError, match="visit criteria"):
        audit_route(result, trace, mission)


def sign(result, mission):
    payload = [1, 1, "v3", mission["segments"], [result["station"]] * 2]
    data = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    mission["events"][0]["detail"]["token"] = hashlib.sha256(data).hexdigest()


@pytest.fixture
def evidence():
    run = dict(id="run", route_id=1, status="SUCCEEDED", attempt=1, provenance={"map_version": "v3"})
    station = [0., 0.]
    paths = [[station, [1., 0.], [1., 1.]], [[1., 1.], [0., 1.]], [[0., 1.], station]]
    mission = dict(run=run, revision=1, segments=[], visits=[], missed=[],
                   events=[dict(kind="SELECTED", run_id="run", detail={})])
    coords = [station, station, [.5, .12], [.9, .05], [.95, .2], [1., .9], [1., .95], [1., .96],
              [1., .96], [.5, .97], [.1, 1.], [.06, 1.], [.04, 1.], [.04, 1.], [.01, .5],
              [.1, .08], [.03, .04]]
    xy = np.array(coords)
    trace = dict(t=4 + np.arange(len(xy)) / 50, xyz=np.column_stack((xy, np.ones(len(xy)))),
                 nav_observed_xy=xy.copy(), stopped=np.ones(len(xy), bool), joint_dwell=np.ones(len(xy), bool))
    result = dict(mission=run.copy(), station=station, step_count=len(xy), phases=[])

    def phase(step, kind, goal=None):
        result["phases"].append(dict(step=step, phase=kind, goal=goal, xy=coords[step], body_and_joints_still=True))

    phase(0, "PREPARE")
    for i, (name, start, verify) in enumerate([("W1", 1, 5), ("W2", 8, 10), ("HOME", 13, 15)]):
        x, y = paths[i][-1]
        mission["segments"].append(dict(name=name, path=paths[i], x=x, y=y, yaw=None, required=True,
                                        inspect=i < 2, radius=.2, corridor=.5, map_version="v3"))
        goal = dict(name=name, run_id="run", attempt=1, id=name+"-id", kind="PATROL", x=x, y=y)
        mission["events"].append(dict(kind="GOAL", detail={"goal": goal}))
        mission["visits"].append(dict(idx=i, name=name, goal_id=goal["id"], run_id="run", attempt=1,
                                      result="NORMAL" if i < 2 else "ARRIVED"))
        phase(start, "NAV", name)
        phase(verify, "VERIFY", name)
        if i < 2:
            phase(verify+1, "INSPECT", name)
            phase(verify+2, "PREPARE")
        else:
            phase(verify+1, "IDLE")
    sign(result, mission)
    return result, trace, mission


def test_distances_use_trunk_xy_and_confirmed_arrivals(evidence, tmp_path):
    result, trace, mission = evidence
    trace["xyz"][:, 2] *= 40  # Height does not contribute to the planar distance.
    trace["nav_observed_xy"][2, 1] = 0.
    np.savez_compressed(tmp_path / "trace.npz", **trace)
    with np.load(tmp_path / "trace.npz", allow_pickle=False) as recorded:
        audit = audit_route(result, recorded, mission)
    assert audit["geometry_ok"] and not audit["hardware_approved"]
    assert audit["planned_m"] == 4
    assert audit["trajectory_m"] == pytest.approx(np.linalg.norm(np.diff(trace["xyz"][:, :2], axis=0), axis=1).sum())
    assert audit["trajectory_m"] > audit["nav_trajectory_m"]
    assert audit["max_deviation_m"] == pytest.approx(.12)
    assert audit["legs"][0]["max_deviation_step"] == 2
    assert [leg["arrival_error_m"] for leg in audit["legs"]] == pytest.approx([.04, .04, .05])
    assert audit["furthest"]["name"] == "HOME"
    json.dumps(audit, allow_nan=False)


def test_held_partway_reports_observed_progress_not_closest_future_leg(evidence):
    result, trace, mission = evidence
    result["mission"]["status"] = mission["run"]["status"] = "HELD"
    mission["visits"] = mission["visits"][:1]
    mission["events"].pop()
    mission["missed"] = ["W2", "HOME"]
    result["phases"] = result["phases"][:7]
    result["phases"][-1].update(phase="HELD", xy=[.42, 1.])
    trace["xyz"][10:, :2] = [.42, 1.]
    trace["xyz"][-1, :2] = [.48, 1.]  # Recoil does not erase the earlier maximum.
    audit = audit_route(result, trace, mission)
    assert not audit["completed"] and not audit["geometry_ok"] and audit["within_corridor"]
    assert audit["furthest"]["name"] == "W2" and audit["furthest"]["step"] == 10
    assert audit["furthest"]["route_progress_m"] == pytest.approx(2.58)
    assert audit["legs"][1]["closest_m"] == pytest.approx(.42)
    assert audit["legs"][1]["closest_step"] == 10
    assert audit["legs"][1]["arrival_error_m"] is None and not audit["legs"][2]["started"]


def test_later_edge_cannot_hide_shortcut(evidence):
    result, trace, mission = evidence
    mission["segments"][0]["path"].extend([[0., 1.], [1., 1.]])
    sign(result, mission)
    trace["xyz"][2, :2] = [.1, 1.]  # On a later edge, not the active pair.
    audit = audit_route(result, trace, mission)
    assert audit["completed"] and audit["within_corridor"]
    assert not audit["geometry_ok"] and not audit["order_ok"]
    assert audit["legs"][0]["max_ordered_deviation_m"] == 1.


def test_terminal_pose_without_prior_visits_cannot_claim_progress(evidence):
    result, trace, mission = evidence
    mission["visits"].clear()
    with pytest.raises(ValueError, match="mandatory visit"):
        audit_route(result, trace, mission)


def test_hold_before_first_goal_has_no_progress(evidence):
    result, trace, mission = evidence
    result["mission"]["status"] = mission["run"]["status"] = "HELD"
    result["phases"] = [dict(result["phases"][0], phase="HELD")]
    mission["events"] = mission["events"][:1]
    mission["visits"].clear()
    trace["xyz"][:, :2] = 0.
    audit = audit_route(result, trace, mission)
    assert not audit["geometry_ok"] and audit["furthest"] is None and audit["max_deviation_m"] is None


@pytest.mark.parametrize("issue", ["far", "moving", "corridor"])
def test_success_status_never_overrides_geometry(evidence, issue):
    result, trace, mission = evidence
    if issue == "far":
        trace["xyz"][-1, :2] = result["phases"][-1]["xy"] = [.21, 0.]
    elif issue == "moving":
        trace["stopped"][7] = False
    else:
        trace["xyz"][2, :2] = [.4, -.5001]
    audit = audit_route(result, trace, mission)
    assert audit["completed"] and not audit["geometry_ok"]
    assert not audit["within_corridor" if issue == "corridor" else "arrivals_ok"]


@pytest.mark.parametrize("issue", ["nonfinite", "time", "shape", "phase", "token", "visit", "run"])
def test_inconsistent_evidence_is_rejected(evidence, issue):
    result, trace, mission = evidence
    if issue == "nonfinite":
        trace["xyz"][2, 0] = np.nan
    elif issue == "time":
        trace["t"][2] += .02
    elif issue == "shape":
        trace["nav_observed_xy"] = trace["nav_observed_xy"][:-1]
    elif issue == "phase":
        result["phases"][1]["step"] = 0
    elif issue == "token":
        mission["segments"][0]["path"][1] = [.9, 0.]
    elif issue == "visit":
        mission["visits"][0]["goal_id"] = "old"
    else:
        result["mission"]["id"] = "other"
    with pytest.raises(ValueError):
        audit_route(result, trace, mission)
