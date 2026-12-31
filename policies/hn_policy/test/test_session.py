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


@pytest.fixture
def holding(ready):
    session, actor, clock, grant = ready
    act = actor.act

    def moving(state):
        q = act(state)
        q[0] += .05
        return q

    actor.act = moving
    session.infer(grant, observed_ms=clock(), state={})
    clock.now += 20
    session.request_hold()
    zero = replace(grant, seq=3, issued_ms=clock(), expires_ms=clock()+40, command=(0., 0., 0.))
    return session, actor, clock, zero


def test_hold_needs_an_active_target_and_cannot_revive_a_retired_session(ready):
    session, actor, _, _ = ready
    with pytest.raises(Refused, match="NO_ACTIVE_TARGET"):
        session.request_hold()
    assert not session.bound
    with pytest.raises(Refused, match="NO_ACTIVE_TARGET"):
        session.request_hold()
    assert not actor.calls and not session.bound


def test_hold_bypasses_actor_and_repetition_cannot_restart_the_ramp(holding):
    session, actor, clock, zero = holding
    hip = []
    for step in range(10):
        session.request_hold()
        permit = replace(zero, seq=zero.seq+step, issued_ms=clock(), expires_ms=clock()+40)
        result = session.infer(permit, observed_ms=clock(), state={"dq": np.zeros(12)})
        assert result.permit is permit and result.sampled_ms == clock()
        hip.append(result.position[0])
        clock.now += 20
    assert actor.calls == 1 and session.bound
    assert .1 < hip[0] < .15 and np.all(np.diff(hip) < 0.)
    np.testing.assert_array_equal(result.position, np.asarray(NOMINAL, np.float32))


@pytest.mark.parametrize("command", [(.01, 0., 0.), (0., -.01, 0.), (0., 0., .01)])
def test_hold_rejects_motion_even_after_valid_zero_and_needs_new_generation(holding, command):
    session, actor, clock, zero = holding
    measured = {"dq": np.zeros(12, np.float32)}
    session.infer(zero, observed_ms=clock(), state=measured)
    clock.now += 20
    move = replace(zero, seq=4, issued_ms=clock(), expires_ms=clock()+40, command=command)
    with pytest.raises(Refused, match="HOLD_LATCHED"):
        session.infer(move, observed_ms=clock(), state=measured)
    assert not session.bound and actor.calls == 1
    clock.now += 1
    with pytest.raises(Refused, match="GENERATION"):
        session.install(actor, 1, assessed_ms=clock(), stopped=True)
    session.install(actor, 2, assessed_ms=clock(), stopped=True)
    clock.now += 20
    fresh = replace(move, generation=2, seq=5, issued_ms=clock(), expires_ms=clock()+40)
    assert session.infer(fresh, observed_ms=clock(), state={}).permit is fresh
    assert actor.calls == 1 and session.bound


def test_hold_cannot_use_a_zero_permit_issued_before_the_stop(holding):
    session, actor, clock, zero = holding
    with pytest.raises(Refused, match="HOLD_LATCHED"):
        session.infer(replace(zero, issued_ms=clock()-1), observed_ms=clock(),
                      state={"dq": np.zeros(12)})
    assert not session.bound and actor.calls == 1


@pytest.mark.parametrize("state", [
    {}, {"dq": np.zeros(11)}, {"dq": np.zeros(13)}, {"dq": np.zeros((1, 12))},
    {"dq": np.zeros(12, int)}, {"dq": [0.]*11 + [np.nan]}, {"dq": [np.inf] + [0.]*11},
])
def test_hold_requires_twelve_finite_measured_rates(holding, state):
    session, actor, clock, zero = holding
    with pytest.raises(Refused, match="HOLD_OBSERVATION"):
        session.infer(zero, observed_ms=clock(), state=state)
    assert not session.bound and actor.calls == 1


def test_hold_never_reuses_the_previous_observation(holding):
    session, actor, clock, zero = holding
    stamp = clock()
    session.infer(zero, observed_ms=stamp, state={"dq": np.zeros(12)})
    clock.now += 20
    with pytest.raises(Refused, match="HOLD_OBSERVATION"):
        session.infer(replace(zero, seq=4, issued_ms=clock()), observed_ms=stamp,
                      state={"dq": np.zeros(12)})
    assert not session.bound and actor.calls == 1


def test_hold_damps_each_measured_rate_in_wire_order(holding):
    session, actor, clock, zero = holding
    rates = np.zeros(12, np.float32)
    rates[2], rates[11] = 1., -1.
    result = session.infer(zero, observed_ms=clock(), state={"dq": rates})
    assert actor.calls == 1
    np.testing.assert_allclose(result.position[1:], (np.asarray(NOMINAL) - .02 * rates)[1:])


def test_revocation_during_rate_read_discards_the_hold_position(holding):
    session, actor, clock, zero = holding

    class RevokedReading(dict):
        def get(self, key, default=None):
            session.revoke()
            return super().get(key, default)

    with pytest.raises(Refused, match="REVOKED"):
        session.infer(zero, observed_ms=clock(), state=RevokedReading(dq=np.zeros(12)))
    assert not session.bound and actor.calls == 1


def test_zero_grant_expiring_during_hold_cannot_produce_a_target(holding):
    session, actor, clock, zero = holding

    class DelayedReading(dict):
        def get(self, key, default=None):
            clock.now = zero.expires_ms
            return super().get(key, default)

    with pytest.raises(Refused, match="EXPIRED"):
        session.infer(zero, observed_ms=clock(), state=DelayedReading(dq=np.zeros(12)))
    assert not session.bound and actor.calls == 1


@pytest.mark.parametrize("consume_zero", [False, True])
def test_repeated_hold_requests_never_extend_active_or_zero_watchdog(ready, holding, consume_zero):
    session, actor, clock, zero = holding
    if consume_zero:
        session.infer(zero, observed_ms=clock(), state={"dq": np.zeros(12)})
    clock.now = (zero if consume_zero else ready[3]).expires_ms - 1
    session.request_hold()
    assert session.bound
    clock.now += 1
    with pytest.raises(Refused, match="EXPIRED"):
        session.request_hold()
    assert not session.bound and actor.calls == 1


def test_hold_during_active_inference_discards_the_in_flight_proposal(ready):
    session, actor, clock, grant = ready
    session.infer(grant, observed_ms=clock(), state={})
    actor.act = lambda state: (session.request_hold(), NOMINAL)[1]
    clock.now += 20
    with pytest.raises(Refused, match="REVOKED"):
        session.infer(replace(grant, seq=3, issued_ms=clock()), observed_ms=clock(), state={})
    assert not session.bound
