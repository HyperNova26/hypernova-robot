# SPDX-License-Identifier: Apache-2.0
"""Correlate battery, position and motion records with the queue and its replay."""
from dataclasses import asdict
import json
import sys
from types import SimpleNamespace as Fields

import numpy as np
import pytest

from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap
from queue_audit import summarize, verify_energy, verify_ownership
import queue_replay
from queue_report import POINTS, STATION, verify_reports
from robustness_trial import CASES
from sensor_trial import GyroNoise
from test_freshness import fresh_recording
from test_repeat_audit import make_case
from test_stand_evidence import save


def battery(stall):
    n, boundary = 370, 20
    last = 275 if stall else 24
    release = last+10
    t = np.arange(n)
    stamp = t/50
    xyz = np.zeros((n, 3))
    xyz[:6, 0] = np.linspace(12.5, 0, 6)
    current = (t >= boundary+3) & (t <= last)
    exits = [8, 14] if stall else [8, 14, 100, 200]
    cost = .002 * np.linalg.norm(np.diff(xyz, axis=0, prepend=xyz[:1]), axis=1)
    cost[exits] += .002
    pack = .145 + np.cumsum((0 if stall else .01)*current-cost)
    published = pack.copy()
    published[exits] += .002
    observed = published.astype(np.float32).astype(float)
    decision = np.r_[observed[0], observed[:-1]]
    phases = [dict(step=i-j, phase="INSPECT" if j else "PREPARE") for i in exits for j in (1, 0)]
    r = dict(step_count=n, phases=phases, held_step=last if stall else None, station=[0., 0.],
             queue=dict(case="stall" if stall else "complete"), trajectory_m=12.5,
             forecast_per_planned_m=.002, consumption_per_measured_m=.002)
    a = dict(observed_at=stamp, pack_soc=pack, soc=observed, decision_soc=decision, charging=current,
             docked=(t >= boundary+2) & (t < release), xyz=xyz, policy_input=np.zeros((n, 3)),
             window_request=np.zeros((n, 3)), charge_item=3*((t >= boundary) & ((t < release) | stall)))
    c = dict(initial_soc=decision[boundary], final_soc=decision[release], required_soc=.125,
             item_id=3, created_at=stamp[boundary], docked_at=stamp[boundary+2],
             started_at=stamp[boundary+3], ended_at=stamp[last+1], separated_at=stamp[release])
    return r, a, c, boundary


@pytest.mark.parametrize("stall", [True, False])
@pytest.mark.parametrize("defect", ["gain", "missing", "future", "stuck", "current", "dock", "out_of_station",
                                    "command", "early", "threshold", "meter", "clock", "foreign", "handoff"])
def test_cannot_pass_with_unmatched_charge_proof(stall, defect):
    r, a, c, k = battery(stall)
    verify_energy(r, a, c, k)
    if defect == "gain":
        a["pack_soc"][k+5:] += .01
    elif defect == "missing":
        r["phases"].pop()
    elif defect == "future":
        c["started_at"] += .02
    elif defect == "stuck":
        a["docked"][-1] = True
    elif defect == "current":
        a["charging"][k+3] = False
    elif defect == "dock":
        a["docked"][k+3] = False
    elif defect == "out_of_station":
        a["xyz"][:, 1] += .3
    elif defect == "command":
        a["window_request"][k+3, 0] = .1
    elif defect == "early":
        c["separated_at"] -= .02
    elif defect == "threshold":
        c["required_soc"] = .11
    elif defect == "meter":
        r["consumption_per_measured_m"] = .001
    elif defect == "clock":
        a["observed_at"][k] = a["observed_at"][k-1]
    elif defect == "foreign":
        a["soc"][k+1] = a["decision_soc"][k+2] = .99
    else:
        a["decision_soc"][k] += .001
    with pytest.raises(ValueError):
        verify_energy(r, a, c, k)


@pytest.mark.parametrize("defect", ["owner", "idle", "pose", "item", "soc", "phase"])
def test_two_jobs_cannot_share_authority_or_lose_position_history(defect):
    r = dict(step_count=20, phases=[dict(step=i, phase=phase, goal="W1")
                                     for i, phase in ((0, "NAV"), (3, "VERIFY"), (13, "NAV"), (16, "VERIFY"))])
    a = dict(policy_input=np.zeros((20, 3)), lease_generation=np.zeros(20, int),
             item=np.array([1]*8+[0]+[2]*10+[0]), decision_soc=np.full(20, .145),
             xyz=np.zeros((20, 3)), nav_observed_xy=np.zeros((20, 2)))
    a["policy_input"][[3, 16], 0] = .25
    a["lease_generation"][[3, 16]] = (1, 2)
    reports = [dict(run=dict(item_id=i, initial_soc=.145, final_soc=.145, status="SUCCEEDED"),
                    events=[dict(kind="NAV2", detail=dict(event="acquire", name="W1", generation=i))])
               for i in (1, 2)]
    verify_ownership(r, a, reports, 9)
    if defect == "owner":
        a["lease_generation"][16] = 1
    elif defect == "idle":
        a["policy_input"][8, 0] = .15
    elif defect == "pose":
        a["nav_observed_xy"][7, 1] += .1
    elif defect == "item":
        a["item"][12] = 1
    elif defect == "soc":
        a["decision_soc"][8] -= .01
    else:
        r["phases"][1]["phase"] = "IDLE"
    with pytest.raises(ValueError):
        verify_ownership(r, a, reports, 9)


def test_batch_never_discards_broken_attempts(tmp_path):
    paths = [tmp_path/"missing", tmp_path/"incomplete"]
    paths[1].mkdir()
    (paths[1]/"result.json").write_text("{}")
    for inputs in ([], paths):
        report = summarize(inputs)
        assert not report["passed"] and not report["repeat_passed"]
        assert [row["directory"] for row in report["runs"]] == list(map(str, inputs))


def recording(case):
    # Unobstructed test grid at campus coordinates. No external map inputs.
    grid = np.full((101, 121), 254, dtype=np.uint8)
    campus = CampusMap(grid, grid > 0, [-51., 115., 0.], STATION, {"synthetic": "fixture"})
    now = 100.
    p = Patrol(":memory:", campus, mode="SIM", clock=lambda: now)
    p.control_version = "M10-MuJoCo-Campus-v3"
    p.campus_status = lambda: dict(ready=True, map_version=campus.version)
    xy, soc, generation = STATION, .145, 0

    def tick(dt=.25, **kwargs):
        nonlocal now
        now += dt
        return p.tick(Observation(*xy, soc=soc, **kwargs))

    def trip():
        nonlocal generation, xy, soc, now
        for i, point in enumerate(POINTS):
            g = tick()
            generation += 1
            identity = [g["id"], g["run_id"], 1]
            for event in ("acquire", "FollowPath", "succeeded"):
                now += .1
                p.record_nav_event(g["run_id"], dict(identity=identity, generation=generation, event=event,
                                                       name=g["name"], sim_time_s=now-100))
            xy = point
            soc -= .009
            p.arrive(*identity)
            tick()
            if i < 2:
                p.inspect("NORMAL", f"sim://synthetic/{g['run_id']}/{g['id']}", run_id=g["run_id"],
                          attempt=1, goal_id=g["id"], captured_at=now)
        return p.report(g["run_id"])

    try:
        for i in range(3 if case == "stall" else 2):
            spec = [dict(x=x, y=y, inspect=True) for x, y in POINTS[:2]]
            saved = p.command(f"s{i}", "save", name=f"Campus {i}", points=spec)
            p.command(f"a{i}", "approve", **saved)
            p.command(f"e{i}", "enqueue", route_id=saved["route_id"], scheduled_at=now+i)
        p.command("start", "arm")
        first = trip()
        tick()
        run_id = p.state["run_id"]
        tick()
        tick(docked=True)
        tick(docked=True, charging=True)
        if case == "complete":
            soc = .151
            tick(docked=True, charging=True)
        else:
            tick(dt=5.1, docked=True, charging=True)
        tick(docked=True)
        tick()
        second = trip() if case == "complete" else p.report(run_id)
        return [first, second], p.rows("SELECT * FROM queue_items ORDER BY id"), case
    finally:
        p.close()


@pytest.fixture(scope="module", params=["complete", "stall"])
def original(request):
    return recording(request.param)


@pytest.fixture
def rows(original):
    from copy import deepcopy
    return deepcopy(original)


def test_m20_two_real_queue_reports_and_one_automatic_charge(rows):
    reports, queue, case = rows
    check = verify_reports(*rows)
    assert check["run_ids"] == [m["run"]["id"] for m in reports]
    assert check["item_ids"] == [1, 2] and check["charge_id"] == queue[-1]["id"]
    assert check["required_soc"] == pytest.approx(.128004) and check["handoff_soc"] == pytest.approx(.118)
    assert check["selected_delay_s"] > 0 and check["charge_duration_s"] > 0
    if case == "complete":
        assert check["visits"] == [3, 3] and check["generations"] == [1, 2, 3, 4, 5, 6]
        assert not check["pending"] and check["status"] == "SUCCEEDED"
    else:
        assert check["visits"] == [3, 0] and check["generations"] == [1, 2, 3]
        assert check["pending"] == [3] and check["status"] == "HELD"


@pytest.mark.parametrize("defect", [
    "owner", "queue", "early", "overlap", "parent", "sensor", "token", "wrong_pack", "reused_goal",
    "stale_generation", "nav_clock", "wrong_visit", "stop", "capture", "motion", "late_charge",
    "duplicate", "premature_end", "handoff", "wrong_target", "missing_end", "ended_without_separation",
    "unexpected_activation", "wrong_charge_reason", "wrong_mode", "wrong_schedule", "detour", "reorder",
])
def test_no_cross_run_contamination_or_unearned_charge(rows, defect):
    (a, b), q, case = rows
    trip = b if case == "complete" else a
    ev = trip["events"]
    nav = [e["detail"] for e in ev if e["kind"] == "NAV2"]
    goals = [e["detail"]["goal"] for e in ev if e["kind"] == "GOAL"]
    c = b["charges"][0]
    if defect == "owner":
        q[1]["run_id"] = a["run"]["id"]
    elif defect == "queue":
        q.reverse()
    elif defect == "early":
        q[1]["scheduled_at"] = a["run"]["started_at"]
    elif defect == "overlap":
        b["run"]["started_at"] = a["run"]["ended_at"]-.1
    elif defect == "parent":
        q[-1]["parent_id"] = q[0]["id"]
    elif defect == "sensor":
        b["samples"][0]["run_id"] = a["run"]["id"]
    elif defect == "token":
        b["events"][0]["detail"]["token"] = a["events"][0]["detail"]["token"]
    elif defect == "wrong_pack":
        c["pack"] = "other"
    elif defect == "reused_goal":
        goals[1]["id"] = goals[0]["id"]
    elif defect == "stale_generation":
        nav[0]["generation"] -= 1
    elif defect == "nav_clock":
        nav[1]["sim_time_s"] = nav[0]["sim_time_s"]
    elif defect == "wrong_visit":
        trip["visits"][0]["evidence"] = "sim://stale"
    elif defect == "stop":
        ev[-1]["detail"]["measured_stop"] = False
    elif defect == "capture":
        next(e for e in ev if e["kind"] == "NORMAL")["detail"]["captured_at"] -= 1
    elif defect == "motion":
        b["samples"][0]["command"] = [.3, 0., 0.]
    elif defect == "late_charge":
        c["created_at"] = c["docked_at"]
    elif defect == "duplicate":
        b["charges"].append(dict(c))
    elif defect == "premature_end":
        c["ended_at"] = c["started_at"]
    elif defect == "handoff":
        a["run"]["final_soc"] += .001
    elif defect == "wrong_target":
        c["required_soc"] -= .01
        b["events"][1]["detail"]["target"] = c["required_soc"]
    elif defect == "missing_end":
        b["events"].remove(next(e for e in b["events"] if e["kind"] == "CHARGE_ENDED"))
    elif defect == "ended_without_separation":
        c["separated_at"] = None
    elif defect == "unexpected_activation":
        b["events"][-1]["kind"] = "REACTIVATED"
    elif defect == "wrong_charge_reason":
        b["events"][1]["detail"]["kind_of_charge"] = "MID"
    elif defect == "wrong_mode":
        b["run"]["provenance"]["mode"] = "MOCK"
    elif defect == "detour":
        goals[0]["path"].insert(-1, [0., 0.])
    elif defect == "reorder":
        q[0]["rank"] = 1
    elif case == "stall":
        q[2]["scheduled_at"] = b["events"][-1]["at"] + 1
    else:
        q[0]["scheduled_at"] = a["run"]["started_at"] + 1
    with pytest.raises(ValueError):
        verify_reports(*rows)


def run(tmp_path, monkeypatch, *, case="complete", defect=None):
    path, r, a, mission = fresh_recording(tmp_path, 0)
    assets = json.loads((path / "assets.json").read_text())
    monkeypatch.setattr(queue_replay, "validate_assets", lambda *_: assets)
    n, warmup = r["step_count"], 3
    # Include charging and a second set of VERIFY windows on one clock.
    # Only phase boundaries enter the physical replay. The database and
    # route validators have their own full-duration fixtures.
    phases = r["phases"]
    phases.pop()
    phases.append(dict(step=156, phase="CHARGING"))
    if case == "complete":
        phases.append(dict(step=160, phase="UNDOCK"))
        for k, goal in zip((162, 168, 174), ("W1", "W2", "HOME")):
            phases.extend([dict(step=k, phase="NAV", goal=goal), dict(step=k+2, phase="VERIFY", goal=goal)])
        phases.append(dict(step=n-1, phase="IDLE"))
    else:
        phases.append(dict(step=n-1, phase="HELD"))
        r["last_reason"] = "CHARGE_STALLED"
    a["settle_verify"][157:] = False
    for current, following in zip(phases, phases[1:]):
        if current["phase"] == "VERIFY":
            a["settle_verify"][current["step"]+1:following["step"]+1] = True
    a["torque"] = np.arange(n*12, dtype=float).reshape(n, 12)/100
    a["t"] = (warmup+np.arange(1, n+1))/50
    a["foot_contacts"] += warmup
    c = CASES["combined13"]
    plant = make_case(tmp_path, "payload")[0]["robustness"]["plant"]
    plant["friction"] = plant["after"]["sliding_friction"] = c.friction
    r["robustness"].update(name="combined13", conditions=asdict(c), plant=plant, contacts=warmup+n)
    noise = GyroNoise(c.sigma_rad_s, c.seed)
    a["gyro_noise"] = np.array([noise.sample(dict(base_ang_vel_b=np.zeros(3)))["base_ang_vel_b"]
                                for _ in range(n+warmup)])[warmup:]
    a["gyro_input"] = a["gyro_noise"].copy()
    a["gyro_input"][1:] += a["omega"][:-1]
    scans = (warmup+n)*2//5
    r.update(queue=dict(case=case), applied_v01_checked=n+warmup, contact_examples=[], contact_steps=700,
             peak_torque_nm=28., lidar_scans=scans, lidar_points=8*scans, obstacle_points=2*scans)
    r["audit"].update(samples=n+warmup)
    r["audit"]["feedback"]["samples"] = (n+warmup)*16
    started = []

    class Plant:
        def __init__(self, *args, comparison, trial, refine, settle_wait):
            assert comparison and refine and settle_wait == 5 and not started
            started.append(True)
            self.refine, self.trial, trial.plant = refine, trial, plant
            self.io = Fields(joints=r["joint_order"], foot_links=r["turn"]["feet"])
            self.audit = Fields(substeps=0, observed={}, digest=r["audit"]["sha256"], summary=lambda: r["audit"])
            self.contact_examples, self.contact_steps, self.self_contacts = [], 700, 0
            self.actor_steps, self.corrected = r["actor_steps"], r["projected_steps"]
            self.peak_torque, self.peak_tilt = 28., r["peak_tilt_deg"]
            self.steps = self.scans = self.points = self.obstacles = 0

        def step(self, command, *, verifying):
            k = self.steps-warmup
            self.steps += 1
            self.audit.substeps += 16
            self.trial.contacts += 1
            previous = a["omega"][k-1] if k > 0 else np.zeros(3)
            self.trial.gyro_input = self.trial.gyro.sample(dict(base_ang_vel_b=previous))["base_ang_vel_b"]
            if k < 0:
                assert not any(command) and not verifying
                return
            assert verifying == a["settle_verify"][k]
            self.stand_blend, self.still = a["stand_blend"][k], bool(a["joint_dwell"][k])
            self.pos, self.raw, self.target = a["xyz"][k], a["raw"][k], a["target"][k]
            self.data = Fields(time=self.steps/50, qpos=np.r_[self.pos, a["quat"][k]], ctrl=a["torque"][k])
            return dict(joint_pos=a["q"][k], joint_vel=a["dq"][k], base_lin_vel_b=a["velocity"][k],
                        base_ang_vel_b=a["omega"][k], command=command)

        def scan(self):
            assert self.steps % 5 in (0, 3)
            self.scans += 1
            self.points += 8
            self.obstacles += 2

    monkeypatch.setitem(sys.modules, "mujoco_gait", Fields(Gait=Plant))
    monkeypatch.setattr(queue_replay, "support", lambda _: 1)
    saved = {key: value.copy() for key, value in a.items()}
    if defect in ("q", "dq", "raw", "target", "xyz", "torque"):
        saved[defect][170, -1] += .001
    elif defect == "missing":
        del saved["torque"]
    elif defect == "clock":
        saved["t"][160:] -= 3.
    elif defect == "phase":
        saved["settle_verify"][165] = False
    elif defect == "profile":
        r["robustness"]["name"] = "delay20"
    elif defect == "failed":
        r["passed"] = False
    elif defect:
        r[defect] += 1
    save(path, r, saved, mission)
    return queue_replay.replay(tmp_path, tmp_path, path)


@pytest.mark.parametrize("case,count", [("complete", 6), ("stall", 3)])
def test_queue_preserves_a_single_warmup_and_sensor_clock(tmp_path, monkeypatch, case, count):
    result = run(tmp_path, monkeypatch, case=case)
    assert result["replay_match"] and result["recorded_passed"] and result["warmup_steps"] == 3
    assert result["physics_steps"] == 16*(result["mission_steps"]+3)
    assert len(result["verify_windows"]) == count
    assert not result["hardware_approved"] and not result["policy_approved"]
    json.dumps(result, allow_nan=False)


def test_matching_physics_cannot_promote_a_failed_attempt(tmp_path, monkeypatch):
    result = run(tmp_path, monkeypatch, defect="failed")
    assert result["replay_match"] and not result["recorded_passed"]


@pytest.mark.parametrize("defect", ["q", "dq", "xyz", "raw", "target", "torque", "missing", "phase", "clock",
                                    "profile", "peak_torque_nm", "contact_steps", "self_contacts", "lidar_scans",
                                    "lidar_points", "obstacle_points"])
def test_reject_changed_physics_or_reset_after_charge(tmp_path, monkeypatch, defect):
    with pytest.raises(ValueError):
        run(tmp_path, monkeypatch, defect=defect)
