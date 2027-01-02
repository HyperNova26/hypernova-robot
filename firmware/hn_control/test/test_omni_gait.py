# SPDX-License-Identifier: Apache-2.0
"""Direction, admission and evidence checks for six-key omnidirectional control."""
import math

import numpy as np
import pytest

import drive_loop
from hn_policy.session import NOMINAL, Permit, Refused, Session
from drive_loop import Drive, StraightTrot, ZERO
from steering_gait import SteeringTrot
from control_trials.direction_check import check_direction, displacement
from omni_gait import OmniTrot

LEFT, RIGHT, TURN, WALK = (0., .30, 0.), (0., -.30, 0.), (0., 0., .6), (.45, 0., .10)


def sample(command, scale=1., policy=OmniTrot):
    actor = policy()
    actor.reset()
    assert tuple(actor.act(dict(command=ZERO))) == NOMINAL
    motion = [actor.act(dict(command=command, dq=np.zeros(12), stride_scale=scale)) for _ in range(51)]
    for _ in range(10):
        q = actor.act(dict(command=ZERO, dq=np.zeros(12)))
    assert not actor.steps and tuple(q) == NOMINAL
    return np.stack(motion)


def test_lateral_stroke_mirrors_both_axles_with_scaled_lift_and_dwell():
    left, right = sample(LEFT), sample(RIGHT)
    assert np.allclose((left[:, ::3]+right[:, ::3])/2, NOMINAL[::3])
    assert np.array_equal(left[:, 1::3], right[:, 1::3])
    assert np.array_equal(left[:, 2::3], right[:, 2::3])
    assert np.allclose(left[-1, ::3]-NOMINAL[::3], [-.07, .07, .07, -.07])
    assert np.allclose(left[-1, 2::3]-NOMINAL[2::3], [.24, -.24, -.24, .24])
    assert np.allclose(sample(LEFT, .7)-NOMINAL, .7*(left-NOMINAL))


@pytest.mark.parametrize("command", [WALK, (-.35, 0., .12), TURN, (0., 0., -.6)])
def test_longitudinal_and_turn_targets_match_m32(command):
    assert np.array_equal(sample(command), sample(command, policy=SteeringTrot))


@pytest.mark.parametrize("command,feedback,scale", [
    ((.25, .30, 0.), np.zeros(12), 1.), ((0., .30, .1), np.zeros(12), 1.),
    (LEFT, None, 1.), (RIGHT, np.zeros(11), 1.), (LEFT, np.full(12, np.nan), 1.),
    (RIGHT, np.zeros(12), 0.), (LEFT, np.ones(12, dtype=int), 1.),
])
def test_malformed_lateral_command_or_observation_retires_session(command, feedback, scale):
    now = 100
    session = Session(1, clock=lambda: now)
    session.install(OmniTrot(), 1, stopped=True, assessed_ms=now)
    now += 20
    session.infer(Permit(1, 1, 1, now, now+40, 1, ZERO), observed_ms=now, state={})
    now += 20
    with pytest.raises(Refused):
        session.infer(Permit(1, 1, 2, now, now+40, 1, command), observed_ms=now,
                      state=dict(dq=feedback, stride_scale=scale))
    assert not session.bound


def make_drive(monkeypatch, policy):
    """Isolate admission with a real boot grant and a synthetic dwell count."""
    monkeypatch.setattr(drive_loop, "StopWorld", lambda *a, **kw: None)

    def call(op, now, *args):
        if op == "boot":
            return dict(ok=True)
        if op == "report":
            return dict(ok=True, valid=False)
        assert op == "begin"
        return dict(ok=True, accepted=args[0], deadline_ms=args[2]//1000-2)

    drive = Drive(None, None, None, call, policy=policy)
    drive.begin_round(40, 1.)
    drive.quiet = 401
    return drive


@pytest.mark.parametrize("policy", [StraightTrot, SteeringTrot])
def test_previous_policies_do_not_gain_lateral_authority(monkeypatch, policy):
    drive = make_drive(monkeypatch, policy())
    assert drive._command(LEFT, 1, False) == ZERO and drive.fault == "UNSUPPORTED_MOTION"


@pytest.mark.parametrize("initial,other", [
    (LEFT, RIGHT), (RIGHT, LEFT), (LEFT, WALK), (TURN, RIGHT), (LEFT, TURN), (WALK, LEFT),
    (RIGHT, (.1, -.3, 0.)), (LEFT, (0., .3, .1)),
])
def test_axis_change_or_mixed_lateral_input_latches_hold(monkeypatch, initial, other):
    drive = make_drive(monkeypatch, OmniTrot())
    assert drive._command(initial, 2, False) == initial
    assert drive._command(other, 2, False) == ZERO and drive.fault == "UNSUPPORTED_MOTION"
    with pytest.raises(ValueError, match="terminal hold"):
        drive._command(initial, 3, False)


@pytest.mark.parametrize("generation,quiet", [(1, 401), (3, 400), (3, 401)])
def test_new_lateral_generation_requires_measured_dwell(monkeypatch, generation, quiet):
    drive = make_drive(monkeypatch, OmniTrot())
    assert drive._command(LEFT, 2, False) == LEFT
    drive.quiet = quiet
    output = drive._command(RIGHT, generation, False)
    assert output == (RIGHT if generation > 2 and quiet >= 401 else ZERO)


def test_body_axes_rotate_with_initial_heading_and_yaw_wraps():
    def pose(x, y, heading):
        return x, y, 0., math.cos(heading/2), 0., 0., math.sin(heading/2)
    assert displacement(pose(0., 1., math.pi/2), pose(-1., 1., math.pi/2)) == pytest.approx([0., 1., 0.])
    assert displacement(pose(0., 0., math.pi-.2), pose(0., 0., .1-math.pi)) == pytest.approx([0., 0., .3])


@pytest.mark.parametrize("key,delta", [
    ("S", [.4, 0., 0.]), ("W", [0., 0., 0.]), ("A", [.1, .1, 0.]), ("D", [0., -.1, .3]),
    ("Z", [0., 0., -.3]), ("X", [.06, .06, -.4]), ("X", [0., math.nan, -.4]),
])
def test_wrong_axis_or_drift_does_not_count_as_motion(key, delta):
    with pytest.raises(ValueError):
        check_direction(key, delta)


@pytest.mark.parametrize("new,manual", [
    ((0., 0., -.6), True), ((0., .3, 0.), True), ((.45, 0., 0.), True), (TURN, False),
])
def test_manual_yaw_generation_cannot_change_sign_axis_or_owner(monkeypatch, new, manual):
    drive = make_drive(monkeypatch, OmniTrot())
    assert drive._command(TURN, 1, False, manual=True) == TURN
    assert drive._command(new, 1, False, manual=manual) == ZERO
    assert drive.fault == "UNSUPPORTED_MOTION"


def test_mixed_key_rejected_but_nav2_can_steer_both_ways(monkeypatch):
    drive = make_drive(monkeypatch, OmniTrot())
    for command in (WALK, TURN, (0., 0., -.6), (.4, 0., -.1)):
        assert drive._command(command, 1, False) == command
    assert drive._command(WALK, 2, False, manual=True) == ZERO
    assert drive.fault == "UNSUPPORTED_MOTION"


@pytest.mark.parametrize("next_gen", [2, 3])
def test_manual_release_permanently_retires_generation(monkeypatch, next_gen):
    drive = make_drive(monkeypatch, OmniTrot())
    assert drive._command(LEFT, 2, False, manual=True) == LEFT
    assert drive._command(ZERO, 0, False, manual=False) == ZERO
    assert drive._command(LEFT, next_gen, False, manual=True) == (LEFT if next_gen > 2 else ZERO)
