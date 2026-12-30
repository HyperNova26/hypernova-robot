# SPDX-License-Identifier: Apache-2.0
"""Offline M12 checks. Real scan and costmap guards, scripted operator and motion telemetry."""
import json
import math
import time
from types import SimpleNamespace as Obj

import numpy as np
import pytest

from campus_runtime import CampusMonitor
from compound_trial import ACTIONS, BLOCKED, STALE, Compound, verify_compound
from hn_patrol.campus_guard import CampusGuard
from moving_obstacle import MovingObstacle
from test_campus_guard import grid, writer
from test_moving_obstacle import FlatScanner, attitude
from test_route import bundle, terrain_case


@pytest.fixture
def trial(tmp_path, terrain_case):
    campus, pixels, _ = terrain_case
    o, lidar = MovingObstacle(campus.station), FlatScanner()
    rot = attitude(math.atan2(1., 4.9))
    s = dict(phase="HELD", queue_state="HELD", reason=BLOCKED, goal=None, run_id="sim", queue_version=2)
    d = Obj(motion=Obj(active=True), actions=1, canceled=0, goal=None, canceling=False,
            patrol=Obj(state=s, map=campus))
    # Bypass ROS subscription creation only. Use the real freeze check and guard.
    m = CampusMonitor.__new__(CampusMonitor)
    m.inputs = Obj(freeze=tmp_path / "freeze_costmap")
    m.guard, m.received, m.last_received_stamp_ns = CampusGuard(campus), 0, 0
    m._writers = lambda: [writer()]
    w = m.world = Obj(driver=d, gait=Obj(still=False), campus_monitor=m, crossing=o, lease_generation=1,
                      crossing_pending=False, crossing_clear=lambda stopped: m.status()["ready"])
    actions = []

    def command(action, **params):
        actions.append(action)
        if o.blocked:
            assert action == "resume"
            raise ValueError(BLOCKED)
        assert params == dict(run_id="sim", expected_queue_version=2)
        assert o.can_resume(w.steps / 50, w.gait.still)
        raise ValueError(m.status()["reason"])

    client, scenario = Obj(beat=lambda: None, command=command), Compound()
    distance, trace = .66, []
    for k in range(500):
        w.steps = 700 + k
        w.x, w.y = np.array(campus.station) + o.forward * distance
        if k % 50 == 0:
            m.receive(grid(pixels, w.steps // 50))
        m.status()
        w.authorized = (.45 if d.motion.active else 0., 0., 0.)
        w.speed_scale = 0. if m.guard.latched else o.speed_scale
        velocity = np.asarray(w.authorized) * w.speed_scale
        distance += velocity[0] / 50
        pos = np.array([w.x, w.y, .3])
        if k * 2 // 5 != (k-1) * 2 // 5:
            o.scan(w.steps / 50, lidar, pos, rot, *lidar.scan(pos, rot))
        if o.blocked:
            w.crossing_pending, d.motion.active, d.canceled = True, False, 1
        stopped = w.gait.still = scenario.held is not None and k >= scenario.held + 10
        d.diag = dict(assessed_steady_ms=time.monotonic_ns() // 1_000_000, ODOM="CURRENT",
                      stop_confirmed="true" if stopped else "false")
        trace.append(dict(command=velocity, policy_input=velocity, generation=1, grid_age_ms=m.guard.age_ms,
                          stopped=stopped, joint_dwell=stopped))
        scenario.step(k, w, Obj(still=stopped, speed=velocity[0]), trace[-1])
        if w.crossing_pending and scenario.wait(k, w, client, stopped):
            break
    extra = scenario.finish(w)
    assert actions == ["resume", *ACTIONS] and not m.inputs.freeze.exists()
    result = dict(**extra, last_reason=BLOCKED, campus=m.status(), measured_stop=stopped, nav_actions=1,
                  canceled=1, events=["acquire", "FollowPath", "revoke", "canceled"])
    report = dict(run=dict(attempt=1, status="HELD"), visits=[], events=[])
    return result, {key: np.asarray([row[key] for row in trace]) for key in trace[0]}, report


def test_post_clear_delivery_does_not_readmit_the_grid(trial):
    result, arrays, report = trial
    verify_compound(result, arrays, report)
    json.dumps(result, allow_nan=False)
    proof = result["compound"]
    assert arrays["grid_delivered_ns"][-1] > proof["last_accepted_stamp_ns"]
    assert result["campus"]["received"] == proof["accepted_before_freeze"]


@pytest.mark.parametrize("key,value", [
    ("authorized", .1), ("authority_active", True), ("generation", 2), ("lease_generation", 2),
    ("command", .1), ("joint_dwell", False), ("stopped", False), ("crossing_pending", False),
    ("local_clear", False), ("grid_latched", False), ("grid_accepted", 99)])
def test_reject_transient_reactivation_or_missing_stop(trial, key, value):
    result, arrays, report = trial
    arrays[key][-5] = value
    with pytest.raises(AssertionError):
        verify_compound(result, arrays, report)


@pytest.mark.parametrize("defect", ["late_stale", "old_delivery", "wrong_denial", "new_attempt", "new_goal"])
def test_reject_unproven_overlap_or_recovery(trial, defect):
    result, arrays, report = trial
    proof = result["compound"]
    if defect == "late_stale":
        arrays["crossing_blocked"][proof["stale_step"]] = False
    elif defect == "old_delivery":
        arrays["grid_delivered_ns"][proof["probe_step"]] = proof["post_clear_delivery_ns"] = (
            proof["last_accepted_stamp_ns"])
    elif defect == "wrong_denial":
        proof["rejected"]["return"] = "RUN_ID_REQUIRED"
    elif defect == "new_attempt":
        report["run"]["attempt"] += 1
    else:
        result["events"].append("acquire")
    with pytest.raises(AssertionError):
        verify_compound(result, arrays, report)
