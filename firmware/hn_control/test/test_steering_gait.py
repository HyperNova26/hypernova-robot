# SPDX-License-Identifier: Apache-2.0
"""Steering, stride scaling and direction changes under Session authority."""
from types import SimpleNamespace

import numpy as np
import pytest

import drive_loop as loop
from hn_policy.session import NOMINAL, Permit, Refused, Session
from robot_world import PERIOD, STEP
from drive_loop import ZERO, Drive
from steering_gait import SteeringTrot

TURN, WALK, BACK = (0., 0., .3), (.4, 0., .2), (-.4, 0., -.2)


def motion(vx, wz, scale=1.):
    policy = SteeringTrot()
    policy.reset()
    assert tuple(policy.act(dict(command=ZERO))) == NOMINAL
    return np.stack([policy.act(dict(command=(vx, 0., wz), dq=np.zeros(12), stride_scale=scale))
                     for _ in range(51)])


@pytest.mark.parametrize("vx", [.4, -.4, 0.])
def test_yaw_reverses_hip_stroke_without_changing_leg_lift(vx):
    left = motion(vx, .3)
    right = motion(vx, -.3)
    assert np.array_equal(left[:, 1::3], right[:, 1::3])
    assert np.array_equal(left[:, 2::3], right[:, 2::3])
    assert np.allclose((left[:, ::3]+right[:, ::3])/2, NOMINAL[::3])
    assert np.max(np.abs(left[:, ::3]-right[:, ::3])) > .04
    assert np.max(np.abs(left[:, 2::3]-NOMINAL[2::3])) > .10
    assert np.allclose(motion(vx, .3, .7)-NOMINAL, .7*(left-NOMINAL))


@pytest.mark.parametrize("vx", [.4, -.4])
def test_approach_shortens_stride(vx):
    assert np.linalg.norm(motion(vx/3, 0.)-NOMINAL) < np.linalg.norm(motion(vx, 0.)-NOMINAL)


@pytest.mark.parametrize("vx,wz", [(.4, .2), (-.4, -.2), (0., 1.), (0., -1.)])
def test_dwell_and_reset_leave_no_previous_step(vx, wz):
    policy = SteeringTrot()
    policy.reset()
    for _ in range(43):
        policy.act(dict(command=(vx, 0., wz), dq=np.zeros(12), stride_scale=1.))
    for _ in range(10):
        q = policy.act(dict(command=ZERO, dq=np.zeros(12)))
    assert tuple(q) == NOMINAL and not policy.steps
    policy.reset()
    assert tuple(policy.act(dict(command=ZERO))) == NOMINAL


@pytest.mark.parametrize("command,state", [
    ((.1, 0., 0.), {}), (ZERO, {}), ((0., .1, 0.), dict(dq=np.zeros(12), stride_scale=1.)),
    ((0., 0., 1.1), dict(dq=np.zeros(12), stride_scale=1.)),
    ((.1, 0., 0.), dict(dq=np.zeros(12), stride_scale=0.)),
    (ZERO, dict(dq=np.zeros(11))), (ZERO, dict(dq=np.full(12, np.nan))),
])
def test_bad_request_or_missing_measurements_revoke_session(command, state):
    now = 100
    session = Session(1, clock=lambda: now)
    session.install(SteeringTrot(), 1, stopped=True, assessed_ms=now)
    now += 20
    session.infer(Permit(1, 1, 1, now, now+40, 1, ZERO), observed_ms=now, state={})
    now += 20
    with pytest.raises(Refused):
        session.infer(Permit(1, 1, 2, now, now+40, 1, command), observed_ms=now, state=state)
    assert not session.bound


@pytest.fixture
def steering(monkeypatch):
    """Exercise the normal admission path with synthetic four-foot samples."""
    world = SimpleNamespace(samples=[], feet=15, seq=0)
    pose = (0., 0., .33, 1., 0., 0., 0.)

    def advance(end):
        for us in range(end-PERIOD+STEP, end+1, STEP):
            world.samples.append((us, pose, np.zeros(6), NOMINAL, np.zeros(12),
                                  None, None, False, False, world.feet))

    def call(op, now, *args):
        if op == "boot":
            return dict(ok=True)
        if op == "begin":
            world.seq, _, deadline, *position = args
            assert len(position) == 12
            return dict(ok=True, accepted=world.seq, deadline_ms=deadline//1000-2)
        assert op == "report"
        return dict(ok=True, valid=bool(world.seq), confirmed=world.seq, applied=world.seq,
                    sample_ms=now//1000, dq=[0]*12)

    world.advance = advance
    monkeypatch.setattr(loop, "StopWorld", lambda *a, **kw: world)
    monkeypatch.setattr(loop, "exchange", lambda w, call, now, fault: (now+320, {"stop": 0}))
    drive = Drive(None, None, None, call, policy=SteeringTrot())
    for _ in range(26):
        drive.step(ZERO, 0, False, 40, 1.)
    assert drive.still
    return drive


@pytest.mark.parametrize("first,opposite", [(WALK, BACK), (BACK, WALK)])
def test_turn_cannot_mask_a_reversal_within_one_generation(steering, first, opposite):
    for command in (TURN, first, TURN):
        steering.step(command, 1, False, 40, 1.)
        assert steering.command == command and not steering.fault
    steering.step(opposite, 1, False, 40, 1.)
    assert steering.command == ZERO and steering.fault == "UNSUPPORTED_MOTION"
    assert steering.event == steering.now-PERIOD
    with pytest.raises(ValueError, match="terminal hold"):
        steering.step(TURN, 2, False, 40, 1.)


@pytest.mark.parametrize("rounds", [25, 26])
def test_turn_requires_measured_dwell_for_new_generation(steering, rounds):
    steering.step(WALK, 1, False, 40, 1.)
    steering.world.feet = 7
    steering.step(ZERO, 0, False, 40, 1.)
    steering.world.feet = 15
    for _ in range(rounds):
        steering.step(ZERO, 0, False, 40, 1.)
    assert steering.quiet == rounds * PERIOD // STEP
    steering.step(TURN, 2, False, 40, 1.)
    if rounds == 25:  # 400 quiet samples, one short of the support threshold.
        assert steering.command == ZERO and steering.fault == "UNSUPPORTED_MOTION"
        return
    assert steering.command == TURN and steering.generation == 2 and not steering.direction
    steering.step(BACK, 2, False, 40, 1.)
    assert steering.command == BACK and steering.direction == -1 and not steering.fault
    steering.step(ZERO, 0, True, 40, 1.)
    with pytest.raises(ValueError, match="terminal hold"):
        steering.step(TURN, 2, False, 40, 1.)
