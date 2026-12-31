# SPDX-License-Identifier: Apache-2.0
"""Unlabelled SIM streams and negative controls for the M25 offline auditor."""
import json
from io import StringIO
from types import SimpleNamespace

import numpy as np
import pytest

from hn_patrol.route import CampusMap
from sensor_plant import SensorRig
from sensor_replay import replay


@pytest.fixture
def campus():
    # A small, asymmetric pair of walls behind and to the right of the dock.
    grid = np.full((201, 241), 254, np.uint8)
    grid[120:123, 63:170] = 0
    grid[90:146, 76:80] = 0
    return CampusMap(grid, np.ones_like(grid, dtype=bool), [-10.05, -10.05, 0.], [0., 0.], {})


def trace(campus, case):
    """Drive the real recorder using only a stand-in for the ROS lease and goal."""
    output = StringIO()
    rig = SensorRig(campus, case, output)
    world = SimpleNamespace(driver=SimpleNamespace(diag={}))
    attempt, held, done, held_steps = 1, False, False, 0
    for k in range(1, 600):
        if case == "crossing" and held and rig.estimator.resume((k-1)/50, stopped=True):
            attempt, held = 2, False
        before = rig.estimator.status(k/50)
        if case == "frame" and k >= 9:
            held = True
        if case == "patrol" and k >= 6 or attempt == 2 and rig.estimator.localizer.pose[0] < .05:
            done = True
        phase = ("IDLE" if done or k == 1 else "HELD" if held else
                 "INSPECT" if case == "frame" and k >= 6 else "NAV")
        goal = f"goal-{attempt}" if phase == "NAV" else None
        now = 20*k + 100
        intent = dict(run="run", attempt=attempt, phase=phase, connected=True, canceling=False,
                      generation=attempt, goal=goal, selected=goal, deadline_ms=now+500,
                      queue="HELD" if held else "ARMED")
        world.authorized = ((.45 if attempt == 1 else -.45) if goal else 0., 0., 0.)
        applied = [v*before["speed_scale"] for v in world.authorized]
        world.steps, world.commands = k, [[k, *applied]]
        (world.x, world.y, world.yaw), _ = rig.measure(k, applied)
        world.last_lease, world.lease_generation = (now, now-5, now+75), attempt
        world.driver.diag["stop_confirmed"] = "false" if any(applied) else "true"
        rig.record(world, intent, before)
        held_steps += int(phase == "HELD")
        if done or (case != "crossing" and held_steps == 2):
            break
        if rig.estimator.status(k/50)["latched"]:
            held = True
    return [json.loads(line) for line in output.getvalue().splitlines()]


def audit(folder, campus, rows, case="patrol"):
    (folder / "ticks.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    return replay(folder, campus, case)


@pytest.mark.parametrize("case,reason", [("patrol", ""), ("frame", "INSPECTION_UNKNOWN"),
                                         ("localization", "LOCALIZATION_LOST"), ("scan", "SCAN_STALE"),
                                         ("crossing", "OBSTACLE_BLOCKED")])
def test_replay_uses_measured_inputs_and_checks_fixtures(tmp_path, campus, case, reason):
    rows = trace(campus, case)
    result = audit(tmp_path, campus, rows, case)
    assert result["fault"] == reason and result["corrections"] > 0
    assert result["steps"] == len(rows) and not result["hardware_approved"]
    if case == "crossing":
        assert result["min_gap_m"] >= .10 and result["resume_step"] > result["fault_step"]
        assert result["slowed_steps"] > 0
    json.dumps(result, allow_nan=False)


@pytest.mark.parametrize("change", [
    lambda r: r.pop(2),
    lambda r: r[1]["truth"].__setitem__(0, .09),
    lambda r: r[1]["estimated"].__setitem__(0, .09),
    lambda r: r[1]["twist"].__setitem__(0, 0.),
    lambda r: r[0]["scan"].__setitem__(0, 1.8),
    lambda r: r[1].update(pedestrian=[2., 1.]),
    lambda r: r[1]["before"].update(ready=False),
    lambda r: r[1]["sensors"].update(matches=-1),
    lambda r: r[1]["intent"].update(connected=False),
    lambda r: r[1]["intent"].update(queue="HELD"),
    lambda r: r[1]["intent"].update(canceling=True),
    lambda r: r[1]["intent"].update(selected="other"),
    lambda r: r[1]["intent"].update(deadline_ms=140),
    lambda r: r[2]["intent"].update(goal="other", selected="other"),
    lambda r: r[1].update(lease=[140, 60, 140]),
    lambda r: r[1].update(generation=3),
    lambda r: r[1].update(authorized=[.9, 0., 0.]),
    lambda r: r[-1].update(stopped=False),
])
def test_reject_corrupt_trace(tmp_path, campus, change):
    rows = trace(campus, "patrol")
    change(rows)
    with pytest.raises(ValueError):
        audit(tmp_path, campus, rows)


def test_no_unconfirmed_or_reused_resume(tmp_path, campus):
    rows = trace(campus, "crossing")
    resumed = next(i for i, r in enumerate(rows) if r["intent"]["attempt"] == 2)
    rows[resumed-1]["stopped"] = False
    with pytest.raises(ValueError, match="invalid crossing resume"):
        audit(tmp_path, campus, rows, "crossing")
    rows[resumed-1]["stopped"] = True
    rows[resumed]["intent"]["attempt"] = 1
    with pytest.raises(ValueError, match="invalid crossing resume"):
        audit(tmp_path, campus, rows, "crossing")


def test_stop_applies_even_on_first_expired_scan_before_new_measurement(tmp_path, campus):
    rows = trace(campus, "scan")
    expired = next(r for r in rows if r["before"]["reason"] == "SCAN_STALE")
    assert expired["intent"]["phase"] == "NAV"
    expired["applied"] = [.1, 0., 0.]
    with pytest.raises(ValueError, match="movement under sensor hold"):
        audit(tmp_path, campus, rows, "scan")
