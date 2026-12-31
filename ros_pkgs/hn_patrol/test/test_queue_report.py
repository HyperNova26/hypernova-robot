# SPDX-License-Identifier: Apache-2.0
"""M20 report tests. Drive the real in-memory queue with synthetic observations, no ROS."""
import numpy as np
import pytest

from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap
from queue_report import STATION, POINTS, verify_reports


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
