# SPDX-License-Identifier: Apache-2.0
"""M21 clock, generation, observation and proposal boundaries. No ROS needed."""
from dataclasses import replace

import numpy as np
import pytest

from hn_policy.session import KD, KP, NOMINAL, SLOTS, Permit, Refused, Session


class TestClock:
    now = 1000

    def __call__(self):
        return self.now


class Stub:
    hardware_revision = "v1"
    joints, kp, kd = SLOTS, KP, KD

    def reset(self):
        self.calls = 0

    def act(self, state):
        self.calls += 1
        self.command = tuple(state["command"])
        return np.array(NOMINAL, np.float32)


@pytest.fixture
def ready():
    clock = TestClock()
    session = Session(13, clock)
    actor = Stub()
    session.install(actor, 1, assessed_ms=clock(), stopped=True)
    clock.now += 20
    return session, actor, clock, Permit(13, 1, 2, clock(), clock()+80, 1, (.5, 0., 0.))


def test_new_stop_new_observations_and_new_authority_are_all_required(ready):
    session, actor, clock, grant = ready
    result = session.infer(grant, observed_ms=clock(), state={})
    assert result.permit is grant and actor.command == grant.command and actor.calls == 1
    with pytest.raises(Refused, match="GENERATION"):
        session.install(Stub(), 2, assessed_ms=clock(), stopped=True)
    session.revoke()
    closed = clock()
    clock.now += 121
    for stopped, assessed in ((False, clock()), (True, closed), (True, clock()+1), (True, clock()-120)):
        with pytest.raises(Refused, match="STOP_UNCONFIRMED"):
            session.install(actor, 2, assessed_ms=assessed, stopped=stopped)
    with pytest.raises(Refused, match="GENERATION"):
        session.install(actor, 1, assessed_ms=clock(), stopped=True)
    session.install(actor, 2, assessed_ms=clock(), stopped=True)
    assert not actor.calls
    clock.now += 1
    with pytest.raises(Refused, match="REPLAY"):
        session.infer(replace(grant, issued_ms=clock(), expires_ms=clock()+80), observed_ms=clock(), state={})
    assert not session.bound and not actor.calls


@pytest.mark.parametrize("change", [
    {"run_id": 12}, {"generation": 2}, {"seq": 0}, {"generation": True}, {"mode": 0}, {"mode": True},
    {"issued_ms": 999}, {"issued_ms": 1021}, {"expires_ms": 1020}, {"expires_ms": 1101},
    {"command": (np.nan, 0, 0)}, {"command": (1., .01, 0)}, {"command": (0., 0., 1.51)},
    {"command": [0, 0, 0]}, {"command": (0, 0)}, {"command": (False, 0, 0)},
])
def test_bad_grants_never_reach_the_policy(ready, change):
    session, actor, clock, grant = ready
    with pytest.raises(Refused):
        session.infer(replace(grant, **change), observed_ms=clock(), state={})
    assert not actor.calls and not session.bound


@pytest.mark.parametrize("change", [{}, {"seq": 3, "issued_ms": 1019}, {"seq": 3, "mode": 2}])
def test_replays_clock_regression_and_source_switch_are_retired(ready, change):
    session, actor, clock, grant = ready
    session.infer(grant, observed_ms=clock(), state={})
    with pytest.raises(Refused):
        session.infer(replace(grant, **change), observed_ms=clock(), state={})
    assert not session.bound and actor.calls == 1


@pytest.mark.parametrize("stamp,state", [(1000, {}), (1021, {}), (1020, {"command": [0]*3}),
                                         (1020, {"last_action": [0]*12})])
def test_cannot_inject_a_command_or_pre_install_observation(ready, stamp, state):
    session, actor, _, grant = ready
    with pytest.raises(Refused, match="OBSERVATION"):
        session.infer(grant, observed_ms=stamp, state=state)
    assert not session.bound and not actor.calls


def test_stop_assessment_can_expire_during_reset():
    clock = TestClock()
    session = Session(1, clock)
    actor = Stub()
    actor.reset = lambda: setattr(clock, "now", 1120)
    with pytest.raises(Refused, match="STOP_UNCONFIRMED"):
        session.install(actor, 1, stopped=True, assessed_ms=1000)
    assert not session.bound


def test_clock_rollback_does_not_restore_previous_mode_or_deadline(ready):
    session, actor, clock, grant = ready
    session.infer(grant, observed_ms=clock(), state={})
    clock.now -= 1
    with pytest.raises(Refused, match="CLOCK"):
        session.tick()
    assert not session.bound
    clock.now = 1200
    session.install(actor, 2, assessed_ms=clock(), stopped=True)
    clock.now += 20
    new = Permit(13, 2, 3, clock(), clock()+80, 2, (-.2, 0., 0.))
    assert session.infer(new, observed_ms=clock(), state={}).permit is new


@pytest.mark.parametrize("elapsed,expected", [(79, True), (80, False), (140, False)])
def test_recheck_deadline_after_inference(ready, elapsed, expected):
    session, actor, clock, grant = ready

    def slow(state):
        clock.now += elapsed
        return NOMINAL

    actor.act = slow
    if expected:
        assert session.infer(grant, observed_ms=clock(), state={}).sampled_ms == clock()
    else:
        with pytest.raises(Refused, match="EXPIRED"):
            session.infer(grant, observed_ms=clock(), state={})
        assert not session.bound


def test_new_grant_cannot_bridge_expired_prior_watchdog(ready):
    session, actor, clock, grant = ready
    session.infer(grant, observed_ms=clock(), state={})
    clock.now = grant.expires_ms
    with pytest.raises(Refused, match="EXPIRED"):
        session.infer(replace(grant, seq=3, issued_ms=clock(), expires_ms=clock()+80),
                      observed_ms=clock(), state={})
    assert actor.calls == 1


@pytest.mark.parametrize("delay", [0, 10])
def test_observation_may_expire_before_motion(ready, delay):
    session, actor, clock, grant = ready
    clock.now = 1120

    def late(state):
        clock.now += delay
        return NOMINAL

    actor.act = late
    motion = replace(grant, issued_ms=clock(), expires_ms=clock()+80)
    with pytest.raises(Refused, match="OBSERVATION" if delay else "EXPIRED"):
        session.infer(motion, observed_ms=1010, state={})
        clock.now += 10
        session.tick()
    assert not session.bound


def test_stop_arriving_during_inference_discards_result(ready):
    session, actor, clock, grant = ready
    actor.act = lambda state: (session.revoke(), NOMINAL)[1]
    with pytest.raises(Refused, match="REVOKED"):
        session.infer(grant, observed_ms=clock(), state={})
    assert not session.bound


@pytest.mark.parametrize("field,value", [
    ("hardware_revision", "proxy"), ("kp", 30), ("kd", float("nan")),
    ("joints", SLOTS[:-1]), ("joints", SLOTS[:-1] + SLOTS[:1]), ("joints", SLOTS[::-1]),
])
def test_adapter_cannot_change_contract_during_a_grant(ready, field, value):
    session, actor, clock, grant = ready
    setattr(actor, field, value)
    with pytest.raises(Refused, match="INCOMPATIBLE|AXES"):
        session.infer(grant, observed_ms=clock(), state={})
    assert not session.bound


@pytest.mark.parametrize("pose", [
    list(NOMINAL)[:-1], np.zeros((1, 12)), np.ones(12, dtype=int),
    [np.nan, *NOMINAL[1:]], [np.inf, *NOMINAL[1:]], [0.30001, *NOMINAL[1:]],
    [.300, .906, *NOMINAL[2:]], [.2006, 1.06855, *NOMINAL[2:]], [.2001, 1.0701, *NOMINAL[2:]],
])
def test_whole_proposal_rejected_even_if_only_wire_or_original_fails(ready, pose):
    session, actor, clock, grant = ready
    actor.act = lambda state: pose
    with pytest.raises(Refused):
        session.infer(grant, observed_ms=clock(), state={})
    with pytest.raises(Refused, match="UNBOUND"):
        session.infer(replace(grant, seq=3), observed_ms=clock(), state={})


def test_joint_names_and_exact_coupling_grid_survive_reordering():
    clock = TestClock()
    actor = Stub()
    actor.joints = SLOTS[::-1]
    pose = np.array([.300, .905, -1.5, -.160, 1.136, *NOMINAL[5:]], np.float32)
    actor.act = lambda state: pose[::-1]
    session = Session(13, clock)
    session.install(actor, 1, stopped=True, assessed_ms=1000)
    clock.now += 20
    result = session.infer(Permit(13, 1, 2, 1020, 1100, 1, (.5, 0., 0.)), observed_ms=clock(), state={})
    np.testing.assert_array_equal(result.position, pose)
