# SPDX-License-Identifier: Apache-2.0
from . import __main__ as rehearsal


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
