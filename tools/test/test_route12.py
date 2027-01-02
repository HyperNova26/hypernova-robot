# SPDX-License-Identifier: Apache-2.0
"""Regression for the navigation-only yaw estimate and the representative patrol verdict."""
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"ros_pkgs/hn_patrol/sim"))
from sim_records.route_odometry import BodyRate, STEP_NS
from hn_sim.scenarios.route12_audit import acceptance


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


def test_remote_held_job_is_auditable_but_never_counts_as_completion(complete):
    from copy import deepcopy
    from hn_sim.scenarios.route12_audit import remote_evidence

    store = "e"*32
    complete.update(held_steps=100, post_hold_motion=0, held_run="2",
                    last=dict(phase="HELD", reason="NAV_FAILED", stopped=True,
                              command=[0., 0., 0.], physics=dict(feedback_axes=12)))
    for i, report in enumerate(complete["reports"], 1):
        report["events"] = [dict(kind="INCIDENT", id=i, at=10*i)]
    complete["reports"][-1]["run"].update(status="HELD", reason="NAV_FAILED")
    complete["runs"] = [r["run"] for r in reversed(complete["reports"])]
    complete["queue"] = [dict(id=2, status="HELD")]
    link = dict(mode="SIM", transport="WSS", profile="loopback", store_id=store,
                calls=dict(claim=1, command=7, heartbeat=31, state=90, report=2, release=1))
    remote = dict(link=link, phase="HELD", reason="NAV_FAILED", stopped=True,
                  queue=deepcopy(complete["queue"]), runs=deepcopy(complete["runs"]),
                  reports=deepcopy(complete["reports"]),
                  clips=[dict(store_id=store, run_id=str(i), kind="INCIDENT", event_id=i, at=10*i,
                              before_ms=5000, after_ms=5000, window_ms=5000, source="SIM",
                              fps=5, frames=51, complete=True) for i in (1, 2)])

    def verified(record=complete, wire=remote, origin=store):
        return remote_evidence(record, wire, complete["reports"], origin)

    assert verified() and not acceptance(complete)
    for flag in (False, 1, None):
        partial = deepcopy(remote)
        partial["clips"][0]["complete"] = flag
        assert not verified(wire=partial)
    assert not verified(origin="d"*32)
    for mutation in (dict(held_steps=20), dict(post_hold_motion=1), dict(held_run="1"),
                     dict(boots=[1, 2]), dict(charging_motion=True)):
        assert not verified(record=dict(complete, **mutation))
    for mutation in (dict(stopped=False), dict(reason=""), dict(queue=[]), dict(clips=remote["clips"][:1]),
                     dict(link=dict(link, transport="HTTP")), dict(link=dict(link, profile="public")),
                     dict(link=dict(link, calls=dict(link["calls"], command=6)))):
        assert not verified(wire=dict(remote, **mutation))
    for field, change in (("after_ms", 0), ("event_id", 1), ("frames", 5), ("run_id", "1")):
        altered = deepcopy(remote)
        altered["clips"][1][field] = change
        assert not verified(wire=altered)
    remote["reports"][1]["run"]["status"] = "SUCCEEDED"
    assert not verified()


def test_long_route_uses_same_two_approved_specs_as_the_operator():
    from sim_scenarios.patrol_routes import CAMPUS_SOC, campus_routes

    class Campus:
        def demo_points(self):
            return [[(1., 2.)], [(3., 4.)]]

    assert CAMPUS_SOC == .55
    assert campus_routes(Campus()) == [
        dict(name="전정대 한 바퀴", points=[(1., 2.)]),
        dict(name="도서관 왕복", points=[(3., 4.)])]
