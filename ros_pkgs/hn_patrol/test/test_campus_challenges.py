# SPDX-License-Identifier: Apache-2.0
"""Offline checks for evidence shared by the M11 ROS scenarios."""
import time
from types import SimpleNamespace as Obj

import numpy as np
import pytest

from campus_challenges import lethal_cells, physical_stop, verify_crossing


def test_physical_rest_is_independent_of_permission_but_needs_fresh_feedback():
    health = dict(assessed_steady_ms=str(time.monotonic_ns() // 1_000_000), ODOM="CURRENT",
                  stop_confirmed="true", reason="HELD", auto_eligible="false")
    d = Obj(diag=health, motion=Obj(active=False), canceling=False, goal=None)
    world = Obj(driver=d, gait=Obj(still=True))
    assert physical_stop(world)
    for obj, attr, value in [(d.motion, "active", True), (d, "canceling", True),
                             (d, "goal", {"id": "pending"}), (world.gait, "still", False)]:
        original = getattr(obj, attr)
        setattr(obj, attr, value)
        assert not physical_stop(world)
        setattr(obj, attr, original)
    for key, value in [("ODOM", "STALE"), ("stop_confirmed", "false"), ("assessed_steady_ms", "0")]:
        d.diag = dict(health, **{key: value})
        assert not physical_stop(world)


def test_only_marked_cells_on_the_correct_side_of_the_grid_count():
    data = np.zeros((32, 32), dtype=np.int8)
    data[-7, 8:12] = [-1, 99, 100, 100]
    data[6, 8] = data[-7, 13] = 100  # opposite row and 50 cm away
    guard = Obj(grid=Obj(data=data.ravel(), info=Obj(height=32, width=32)),
                campus=Obj(world_to_pixel=lambda point: (8, 6)))
    assert lethal_cells(guard, np.array([1., 2.])) == 2
    data[-7, 10:12] = 0
    assert not lethal_cells(guard, np.array([1., 2.]))


@pytest.fixture
def crossing():
    n = 41
    r = dict(resume_rejected="MOVING_OBSTACLE", injection_step=0,
             crossing=dict(held_step=5, stopped_step=7, clear_step=10, resumed_step=35,
                           first_seen_s=.01, slowed_s=.02, blocked_s=.1, cleared_s=.2,
                           occupied_stamp_ns=150_000_000, clear_stamp_ns=200_000_000, peak_lethal_cells=1,
                           min_gap_50hz_m=.95, max_visible=50, initial_generation=1))
    a = dict(authorized=np.zeros((n, 3)), scale=np.ones(n), lease_generation=np.ones(n, int),
             joint_dwell=np.ones(n, bool), stopped=np.ones(n, bool))
    a["authorized"][[2, 36, 40], 0] = .45
    a["scale"][2] = .7
    a["lease_generation"][36:] = 2
    a["lease_generation"][40] = 3
    a["policy_input"] = a["authorized"] * a["scale"][:, None]
    a["command"] = a["policy_input"].copy()
    report = dict(run=dict(attempt=2), visits=[dict(attempt=2)], events=[dict(kind="REACTIVATED")])
    return r, a, report


def test_resumed_generation_is_from_the_first_moving_sample(crossing):
    result, arrays, report = crossing
    verify_crossing(result, arrays, report)
    assert result["crossing"]["resumed_generation"] == 2
    assert result["crossing"]["first_motion_step"] == 36


@pytest.mark.parametrize("column,index,value", [
    ("lease_generation", 36, 1), ("scale", 2, 1.), ("command", 9, .1),
    ("authorized", 8, .2), ("policy_input", 10, .2), ("joint_dwell", 35, False), ("stopped", 7, False)])
def test_reject_early_motion_or_mismatched_authority(crossing, column, index, value):
    result, arrays, report = crossing
    arrays[column][index] = value
    with pytest.raises(AssertionError):
        verify_crossing(result, arrays, report)


@pytest.mark.parametrize("field,value", [("peak_lethal_cells", 0), ("clear_stamp_ns", 199_999_999),
                                         ("occupied_stamp_ns", 200_000_000)])
def test_reject_unproven_grid_transition(crossing, field, value):
    result, arrays, report = crossing
    result["crossing"][field] = value
    with pytest.raises(AssertionError):
        verify_crossing(result, arrays, report)
