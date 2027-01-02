# SPDX-License-Identifier: Apache-2.0
"""Check gait samples and long-route evidence without requiring robot assets."""
import hashlib
import json
import math

import numpy as np
import pytest

from gait_audit import GaitAudit, PROFILE
from library_replay import check_trace
from long_audit import audit_route


JOINTS = json.loads(PROFILE.read_bytes())["joints"]
NAMES = tuple(reversed(JOINTS))
ZERO = [0.] * 12


def pose(**changes):
    return [changes.get(name, JOINTS[name]["nominal_rad"]) for name in NAMES]


@pytest.mark.parametrize("names", [None, NAMES[:-1], NAMES + ("extra",), NAMES[:-1] + (NAMES[0],),
                                    NAMES[:-1] + ("FL_hip",)])
def test_exact_joint_names(names):
    with pytest.raises(ValueError):
        GaitAudit(names)


def test_named_targets_count_ticks_and_constraints_separately():
    audit = GaitAudit(iter(NAMES))
    assert not audit.target(pose(FL_hip_joint=.3, FL_thigh_joint=.905, FR_hip_joint=.15))
    for _ in range(16):
        audit.feedback(pose(), ZERO)
    raw = pose(FR_hip_joint=-.3, FR_thigh_joint=.906, RL_calf_joint=-2.101)
    before = raw.copy()
    assert set(audit.target(raw)) == {"FR_coupled", "RL_calf_joint"}
    assert raw == before
    for _ in range(16):
        audit.feedback(pose(), ZERO)
    result = audit.summary()
    assert result["complete"] and not result["hardware_approved"] and not result["enforced"]
    assert result["samples"] == 2 and result["raw_outside_steps"] == 1
    assert result["by_constraint"] == {"FR_coupled": 1, "RL_calf_joint": 1}
    assert result["first_outside"]["step"] == 1 and result["first_outside"]["time_s"] == .02
    assert result["first_outside"]["target_rad"]["FR_hip_joint"] == -.3
    assert result["feedback"]["command"]["outside_steps"] == 0
    json.dumps(result, allow_nan=False)


def test_rounding_can_create_or_hide_a_coupling_violation():
    audit = GaitAudit(NAMES)
    assert audit.target(pose(FL_hip_joint=.2006, FL_thigh_joint=1.06855)) == ["FL_coupled"]
    for _ in range(16):
        audit.feedback(pose(), ZERO)
    assert audit.target(pose(FR_hip_joint=-.2001, FR_thigh_joint=1.0701)) == ["FR_coupled"]
    result = audit.summary()
    assert result["raw_outside_steps"] == result["outside_after_mrad_rounding"] == 1
    assert result["outside_either_steps"] == 2
    assert result["first_rounded_outside"]["time_s"] == 0.
    assert result["first_rounded_outside"]["target_rad"]["FL_hip_joint"] == .201
    assert result["rounded_by_constraint"] == {"FL_coupled": 1}
    assert result["first_outside"]["constraints"] == ["FR_coupled"]


def test_half_mrad_ties_round_away_from_zero():
    audit = GaitAudit(NAMES)
    audit.target(pose(FL_hip_joint=.3005, FR_hip_joint=-.3005))
    rounded = audit.summary()["first_rounded_outside"]["target_rad"]
    assert rounded["FL_hip_joint"] == .301 and rounded["FR_hip_joint"] == -.301


@pytest.mark.parametrize("leg,hip", [("FL", .2006), ("FR", -.2006)])
def test_applied_checks_rounded_coupling_and_preserves_proposal(leg, hip):
    audit = GaitAudit(NAMES)
    raw = pose(**{leg + "_hip_joint": hip, leg + "_thigh_joint": 1.06855})
    original = raw.copy()
    with pytest.raises(ValueError, match="unsafe applied"):
        audit.applied(raw)
    bounded = audit.applied(raw, comparison=True)
    assert raw == original and audit.applied(bounded) == bounded
    assert bounded[NAMES.index(leg + "_thigh_joint")] == 1.068


def test_comparison_rejects_nonfinite_before_projection():
    with pytest.raises(ValueError, match="finite"):
        GaitAudit(NAMES).applied(pose(FL_hip_joint=math.inf), comparison=True)


def test_feedback_separates_soft_command_model_and_speed_limits():
    audit = GaitAudit(NAMES)
    audit.target(pose())
    # 1.385 rad is between the soft and command coupling caps.
    audit.feedback(pose(FR_hip_joint=-.2, FR_thigh_joint=1.055), [30.] * 12)
    audit.feedback(pose(RL_hip_joint=1.1), [-30.01] + ZERO[1:])
    result = audit.summary()
    assert result["outside_either_steps"] == 0 and not result["complete"]
    fb = result["feedback"]
    assert fb["soft"]["first_outside"]["constraints"] == ["FR_coupled"]
    assert fb["soft"]["first_outside"]["time_s"] == 1 / 800
    assert fb["command"]["by_constraint"] == fb["upstream_model"]["by_constraint"] == {"RL_hip_joint": 1}
    assert fb["velocity"]["by_constraint"] == {NAMES[0]: 1}
    assert fb["velocity"]["first_outside"]["time_s"] == 2 / 800


def test_all_twelve_axes_must_be_quiet_for_400_intervals():
    audit = GaitAudit(NAMES)
    for step in range(401):
        if step % 16 == 0:
            audit.target(pose())
        assert not audit.joints_still
        audit.feedback(pose(), [-.02] * 12)
    assert audit.joints_still
    audit.feedback(pose(), ZERO[:-1] + [.02001])
    assert not audit.joints_still
    fb = audit.summary()["feedback"]
    assert fb["quiet_s"] == 0 and fb["longest_quiet_s"] == .5
    assert fb["first_still_s"] == 401 / 800


@pytest.mark.parametrize("bad", [None, ZERO[:-1], ZERO + [0.], [math.nan], [math.inf],
                                  ZERO[:-1] + [-math.inf], [False] * 12, ["0"] * 12])
def test_invalid_observations_and_targets_fail(bad):
    audit = GaitAudit(NAMES)
    for fn, args in [(audit.target, (bad,)), (audit.feedback, (bad, ZERO)), (audit.feedback, (pose(), bad))]:
        with pytest.raises(ValueError):
            fn(*args)
    assert not audit.joints_still and not audit.summary()["complete"]


def test_missing_substep_cannot_be_hidden_by_extra_samples_on_the_next_tick():
    audit = GaitAudit(NAMES)
    assert not audit.summary()["complete"]
    for n in (15, 17):
        audit.target(pose())
        for _ in range(n):
            audit.feedback(pose(), ZERO)
    assert not audit.summary()["complete"]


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
