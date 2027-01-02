# SPDX-License-Identifier: Apache-2.0
"""Compare independent power cutoff and stop evidence before accepting a handoff."""
from dataclasses import replace
import math

import pytest

from m6_sim import __main__ as rehearsal
from m6_sim.power import TestLoad as Load, Trial, audit, run_scenarios, trace


def test_power_scenarios():
    cases = run_scenarios()
    assert all(v["passed"] for v in cases.values())
    assert [k for k, v in cases.items() if v["verdict"] == "SIM_CUTOFF_CONFIRMED"] == ["independent"]
    observed = cases["independent"]["observed"]
    assert observed == dict(before_v=25.2, nc2_ms=0, coil_off_ms=0, open_ms=20,
                            low_ms=150, qualified_ms=250, release_ms=400)
    assert cases["independent"]["motion_stop"] == "NOT_OBSERVED"


@pytest.mark.parametrize("update", [
    dict(lead="  "), dict(attendant="sim-lead "), dict(fixture_secured=False),
    dict(low_v=None), dict(low_v=math.inf), dict(low_for_ms=0), dict(deadline_ms=400),
])
def test_missing_setup_or_invalid_profile(update):
    assert audit(trace(Load()), Trial(**update))["verdict"] in ("SETUP_INCOMPLETE", "INVALID_TEST_PROFILE")


@pytest.mark.parametrize("field,bad", [
    ("bus_v", None), ("bus_v", math.nan), ("bus_v", math.inf), ("bus_v", -1.),
    ("bus_v", True), ("nc2_pressed", 1), ("contact_closed", 0), ("coil_powered", None),
])
def test_bad_measurement_after_success_cannot_be_ignored(field, bad):
    samples = trace(Load())
    samples[-1] = replace(samples[-1], **{field: bad})
    assert audit(samples)["verdict"].endswith("_UNKNOWN")


def test_time_window_and_release():
    samples = trace(Load())
    assert audit([])["verdict"] == "INCOMPLETE_TRACE"
    assert audit(samples[:-12])["verdict"] == "INCOMPLETE_TRACE"
    assert audit(samples[2:])["verdict"] == "NO_BASELINE"
    assert audit(samples[:4] + samples[6:])["verdict"] == "STALE_OR_UNORDERED"
    assert audit(samples[:4] + samples[3:])["verdict"] == "STALE_OR_UNORDERED"
    assert audit(samples, Trial(deadline_ms=250))["verdict"] == "SIM_CUTOFF_CONFIRMED"
    assert audit(samples, Trial(deadline_ms=249))["verdict"] == "VOLTAGE_REMAINS"


def test_independent_contact_and_voltage():
    samples = trace(Load())
    samples[2] = replace(samples[2], bus_v=0.)
    assert audit(samples)["verdict"] == "CONTACT_VOLTAGE_CONFLICT"
    assert audit(trace(Load(decay_ms=100)))["verdict"] == "VOLTAGE_REMAINS"


def test_delayed_delivery_does_not_change_the_press_or_release_window():
    samples = trace(Load())
    delayed = [replace(r, time_ms=r.time_ms + 10) for r in samples]
    assert audit(delayed) == audit(samples)
    assert audit(delayed[:-2])["verdict"] == "INCOMPLETE_TRACE"
    shifted = [replace(r, measured_ms=r.measured_ms - 10) for r in samples]
    assert audit(shifted)["verdict"] == "BASELINE_CONFLICT"


def test_known_failure_is_not_conflated_with_hardware_success():
    stop = dict(passed=True, state="MOVING", stop_confirmed=False, fell=False, policy_steps=400,
                m3_target_check=dict(raw_outside_steps=395))
    groups = dict(power=rehearsal.power.run_scenarios(), stop=rehearsal.physics.observation_scenarios(),
                  axes={str(i): dict(passed=True) for i in range(70)},
                  handoff={case: dict(passed=True) for case in rehearsal.handoff.CASES})
    groups["stop"].update(stop_forward=stop, stop_turn=stop)
    outcome = rehearsal.summarize(groups, physics_requested=True)
    assert not outcome["unexpected"] and not outcome["hardware_authorized"]
    assert outcome["real_test"] == "NOT_RUN"
    assert "STABLE_STOP_UNCONFIRMED" in outcome["blockers"]
    assert "JOINT_LIMIT_VIOLATION" in outcome["blockers"]
    assert "POLICY_NOT_FULLY_TESTED" not in outcome["blockers"]
    assert outcome["policy_4999"]["stop_forward"]["distance_until_confirmation_m"] is None


def test_axis_trials_require_independent_cutoff(monkeypatch):
    def forbidden():
        raise AssertionError("cannot start a simulated joint stage with a failed power test")

    monkeypatch.setattr(rehearsal.power, "run_scenarios", lambda: {"independent": dict(passed=False)})
    monkeypatch.setattr(rehearsal.axes, "run_scenarios", forbidden)
    monkeypatch.setattr(rehearsal.handoff, "run_scenarios", lambda: {})
    outcome = rehearsal.run()["summary"]
    assert set(outcome["unexpected"]) == {"power/CASE_COUNT", "power/independent", "axes/CASE_COUNT",
                                          "handoff/CASE_COUNT"}
    assert set(outcome["blockers"]) >= {"UNQUALIFIED_POWER_FIXTURE", "AXIS_TRIALS_NOT_RUN", "REGRESSION",
                                       "POLICY_NOT_FULLY_TESTED", "ROS_GRAPH_NOT_RUN"}
    assert outcome["counts"]["axes"]["executed"] == 0 and not outcome["hardware_authorized"]


def test_requested_suites_must_not_silently_disappear():
    groups = dict(power=rehearsal.power.run_scenarios(), stop=rehearsal.physics.observation_scenarios())
    quick = rehearsal.summarize(groups)
    full = rehearsal.summarize(groups, ros=True, physics_requested=True)
    assert set(quick["unexpected"]) == {"handoff/CASE_COUNT", "axes/CASE_COUNT"}
    assert set(full["unexpected"]) == set(quick["unexpected"]) | {
        "ros/CASE_COUNT", "stop/CASE_COUNT", "stop/MISSING_POLICY_RUN"}
    assert "REGRESSION" in full["blockers"]
    del groups["power"]["open_with_voltage"]
    assert not rehearsal.power_qualified(groups["power"])
