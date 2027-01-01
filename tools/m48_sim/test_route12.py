# SPDX-License-Identifier: Apache-2.0
"""Regression for the navigation-only yaw estimate and the representative patrol verdict."""
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"ros_pkgs/hn_patrol/test"))
from m36_route_odom import BodyRate, STEP_NS
from route12_audit import acceptance


def test_navigation_yaw_removes_cyclic_sway_without_clipping_a_real_turn():
    rate = BodyRate()
    for i in range(100):
        sample = 1.25 + 1.4 * math.sin(6*math.pi*i/50)
        filtered = rate.update(i*STEP_NS, sample)
        if i >= 16:
            assert filtered == pytest.approx(1.25, abs=.01)
    # The original gyro and the guard's rate limits are independent of this topic.
    assert rate.update(101*STEP_NS, -2.) == -2.
    with pytest.raises(ValueError):
        rate.update(102*STEP_NS, math.nan)


@pytest.fixture
def complete():
    jobs, reports = [], []
    for i in (1, 2):
        jobs.append(dict(id=i, route_id=i, scheduled_at=5*i))
        visits = [dict(name=name, result=value, at=10*i+1, evidence="image")
                  for name, value in [("W1", "INCIDENT"), ("W2", "NORMAL"), ("HOME", "ARRIVED")]]
        run = dict(id=str(i), status="SUCCEEDED", item_id=i, route_id=i,
                   started_at=10*i, ended_at=10*i+4, provenance=dict(joint_feedback="IF12_GO_SIM_12"))
        reports.append(dict(run=run, route_evidence="SNAPSHOT", visits=visits, charges=[], missed=[], unfinished=[]))
    reports[1]["charges"].append(dict(kind="PRE", initial_soc=.52, required_soc=.64, final_soc=.67,
                                      started_at=20., ended_at=20.5, separated_at=20.9))
    arrivals = [dict(name=name, stopped=True, axes=12, physical_m=.18, measured_m=.14)
                for name in ["W1", "W2", "HOME"] * 2]
    return dict(jobs=jobs, reports=reports, arrivals=arrivals, queue=[], held_steps=0, stop_confirmed=True, fault_hold=False,
                fault="", halt=None, boots=[1], charging_motion=False, min_soc=.1, walking=["1", "2"])


@pytest.mark.parametrize("mutation", [dict(min_soc=.099), dict(stop_confirmed=False), dict(fault_hold=True),
                                       dict(held_steps=1), dict(boots=[1, 2]), dict(walking=["1"]),
                                       dict(charging_motion=True), dict(queue=[1]), dict(fault="POLICY_REFUSED")])
def test_acceptance_rejects_incomplete_sim(complete, mutation):
    assert acceptance(complete)
    assert not acceptance(dict(complete, **mutation))


def test_acceptance_requires_charge_and_panel_evidence(complete):
    charge, = complete["reports"][1]["charges"]
    charge["final_soc"] = .63
    assert not acceptance(complete)
    charge["final_soc"] = .67
    complete["reports"][1]["visits"][0]["evidence"] = None
    assert not acceptance(complete)


def test_estimated_arrival_does_not_override_physics(complete):
    complete["arrivals"][-1]["physical_m"] = .21
    assert not acceptance(complete)
