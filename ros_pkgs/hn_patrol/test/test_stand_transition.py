# SPDX-License-Identifier: Apache-2.0
"""Check that only a verified arrival can shorten the reference stand delay."""
from types import SimpleNamespace

import numpy as np
import pytest

from stand_replay import ArrivalReplay
from stand_transition import advance, profile

ZERO = (0., 0., 0.)


@pytest.mark.parametrize("wait", [5, 10, 25])
def test_exact_wait_and_half_second_blend_do_not_restart(wait):
    idle, previous = 0, False
    for k in range(1, 80):
        verifying = k <= wait + 12
        idle, w = advance(idle, ZERO, wait, verifying=verifying, previous=previous)
        assert w == min(25, max(0, k - wait))/25
        previous = verifying
    # An unrelated moving command still leaves stand immediately.
    assert advance(idle, (0., .05, 0.), wait, verifying=False, previous=False) == (0, 0.)


@pytest.mark.parametrize("wait", [5, 10, 25, None])
def test_ordinary_nav_and_fault_holds_keep_the_reference(wait):
    idle = 0
    for k in range(1, 55):
        idle, w = advance(idle, ZERO, wait, verifying=False, previous=False)
        assert w == max(0., min(1., (k - 25)/25))
    for cmd in [(.05, 0., 0.), (0., 0., -.05), (.04, -.04, 0.)]:
        assert advance(idle, cmd, wait, verifying=False, previous=False) == (0, 0.)


def test_never_reverse_an_existing_transition_or_join_motion_to_stand():
    assert advance(39, ZERO, 5, verifying=True, previous=False) == (40, .6)
    assert advance(1, ZERO, 25, verifying=True, previous=False) == (2, 0.)
    assert advance(1, ZERO, 5, verifying=True, previous=False) == (21, 0.)
    with pytest.raises(ValueError):
        advance(0, (0., 1e-9, 0.), 5, verifying=True, previous=False)
    with pytest.raises(ValueError):
        advance(0, ZERO, None, verifying=True, previous=False)


@pytest.mark.parametrize("wait", [True, None, -1, 0, 1, 5., "10", 26])
def test_invalid_profile_is_not_an_experiment(wait):
    with pytest.raises(ValueError):
        profile(wait)


def evidence():
    result = dict(settle=profile(5), timing={}, robustness={}, step_count=6, phases=[
        dict(step=0, phase="NAV", goal="W1"), dict(step=1, phase="VERIFY", goal="W1"),
        dict(step=4, phase="INSPECT", goal="W1")])
    trace = dict(settle_verify=np.array([False, False, True, True, True, False]), stand_blend=np.zeros(6))
    return result, trace


def test_post_step_phase_and_800hz_counts_are_kept_separate():
    data, trace = evidence()
    replay = ArrivalReplay(data, trace)
    count = SimpleNamespace(steps=12)
    audit = SimpleNamespace(substeps=100, observed=dict(soft=count))
    gait = SimpleNamespace(audit=audit, self_contacts=2, stand_blend=0.,
                           io=SimpleNamespace(joints=["hip"]), target=np.array([.3]))
    for k in range(6):
        assert replay.enter(k, gait) == (2 <= k <= 4)
        audit.substeps += 16
        count.steps += 4
        replay.observe(k, gait, dict(joint_pos=np.array([.1 if k == 3 else .2])))
    row, = replay.windows
    assert (row["goal"], row["start"], row["end"], row["substeps"]) == ("W1", 2, 4, 48)
    assert row["outside_substeps"] == {"soft": 12} and row["self_contact_steps"] == 0
    assert row["max_tracking_error_rad"] == pytest.approx(.2) and row["peak_tick"] == 3


@pytest.mark.parametrize("fault", ["mask", "dtype", "nan", "phase", "blend", "owner"])
def test_replay_rejects_wrong_timing_or_independent_changes(fault):
    result, trace = evidence()
    if fault == "mask":
        trace["settle_verify"] = np.roll(trace["settle_verify"], -1)
    elif fault == "dtype":
        trace["settle_verify"] = trace["settle_verify"].astype(int)
    elif fault == "nan":
        trace["stand_blend"][1] = float("nan")
    elif fault == "phase":
        result["settle"]["phase"] = "NAV"
    elif fault == "owner":
        del result["timing"]
    else:
        trace["stand_blend"][0] = .1
    with pytest.raises(ValueError):
        replay = ArrivalReplay(result, trace)
        replay.observe(0, SimpleNamespace(stand_blend=0.), {})
