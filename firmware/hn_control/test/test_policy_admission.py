# SPDX-License-Identifier: Apache-2.0
"""Guard-to-policy admission and final veto with a deterministic host clock."""
from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np
import pytest

from hn_policy.patrol import PatrolPolicy, matched_permit
from hn_policy.session import KD, KP, NOMINAL, SLOTS, Permit, Refused


ALL = (1 << len(SLOTS)) - 1
MS = 1_000_000
LEASE = (1020.25, 1018, 1098)
TWIST = [.45, 0., -.1]
COMMAND = tuple(map(float, np.asarray(TWIST, dtype=np.float32)))
GRANT = Permit(17, 4, 42, 1018, 1098, 1, COMMAND)


class Actor:
    hardware_revision = "v1"
    joints, kp, kd = SLOTS, KP, KD

    def reset(self):
        self.calls = []

    def act(self, state):
        self.calls.append(tuple(state["command"]))
        return np.array(NOMINAL, dtype=np.float32)


def sample(**changes):
    return dict(run_id=17, generation=4, mode=1, seq=42, retired=False, issued_ms=1018,
                expires_ms=1098, received_ms=1019.75, velocity=TWIST, twist=TWIST.copy()) | changes


@pytest.fixture
def ready():
    policy, actor = PatrolPolicy(17), Actor()
    policy.advance(1000 * MS)
    policy.install(actor, 4, 1, 41, stopped=True, assessed_ms=999, finished=lambda: 1001 * MS + 1)
    policy.advance(1020 * MS)
    return policy, actor


@pytest.mark.parametrize("scale", [.7, 1.])
def test_original_twist_and_owner_survive_float32_then_speed_limit(ready, scale):
    policy, actor = ready
    cmd = tuple(v * scale for v in COMMAND)
    grant = matched_permit(sample(), LEASE, cmd, scale)
    assert grant == replace(GRANT, command=cmd)
    proposal = policy.propose(grant, {}, 1002)
    assert proposal.permit is grant and proposal.position == pytest.approx(NOMINAL)
    assert actor.calls == [pytest.approx(cmd)]
    assert policy.consume(proposal, 1021 * MS, 42, 1098, 1098) == 40
    assert policy.pending is None and policy.session.bound


@pytest.mark.parametrize("change", [
    dict(retired=True), dict(velocity=None), dict(velocity=[.45, 0.]), dict(velocity=[True, 0., 0.]),
    dict(velocity=[float("nan"), 0., 0.]), dict(velocity=[.9, .9, 0.], twist=[.9, .9, 0.]),
    dict(twist=[.45, 0., -.1000000001]), dict(issued_ms=1017), dict(expires_ms=1099),
    dict(received_ms=1017.99), dict(received_ms=1020.26),
])
def test_missing_retired_malformed_or_unpaired_twist(change):
    with pytest.raises(Refused, match="TWIST"):
        matched_permit(sample(**change), LEASE, COMMAND, 1.)


@pytest.mark.parametrize("command,scale", [
    (COMMAND, .7), (COMMAND, .6), (tuple(TWIST), 1.), ((0., 0., 0.), 1.),
])
def test_speed_limiter_cannot_rewrite_guard_input(command, scale):
    with pytest.raises(Refused, match="COMMAND"):
        matched_permit(sample(), LEASE, command, scale)


@pytest.mark.parametrize("change", [
    dict(run_id=18), dict(generation=3), dict(generation=5), dict(mode=2), dict(seq=41),
    dict(issued_ms=1001, expires_ms=1081), dict(issued_ms=1021), dict(expires_ms=1020),
])
def test_install_decision_and_wrong_owner_never_reach_actor(ready, change):
    policy, actor = ready
    with pytest.raises(Refused):
        policy.propose(replace(GRANT, **change), {}, 1019)
    assert not actor.calls and not policy.session.bound and policy.pending is None


@pytest.mark.parametrize("observed_ms", [1000, 1001, 1021])
def test_observation_must_follow_completed_reset_and_precede_use(ready, observed_ms):
    policy, actor = ready
    with pytest.raises(Refused, match="OBSERVATION"):
        policy.propose(GRANT, {}, observed_ms)
    assert not actor.calls and not policy.session.bound


def test_old_measurement_expires_even_with_live_grant(ready):
    policy, actor = ready
    policy.advance(1130 * MS)
    with pytest.raises(Refused, match="OBSERVATION"):
        policy.propose(replace(GRANT, issued_ms=1129, expires_ms=1209), {}, 1010)
    assert not actor.calls and not policy.session.bound


def test_invalid_actor_layout_and_slow_reset_cannot_arm():
    policy, actor = PatrolPolicy(17), Actor()
    policy.advance(1000 * MS)
    actor.joints = (*SLOTS[:-1], SLOTS[0])
    with pytest.raises(Refused, match="AXES"):
        policy.install(actor, 1, 1, 1, stopped=True, assessed_ms=999, finished=lambda: 1001 * MS)
    with pytest.raises(Refused, match="STOP_UNCONFIRMED"):
        policy.install(Actor(), 1, 1, 1, stopped=True, assessed_ms=999, finished=lambda: 1119 * MS)
    assert not policy.session.bound


def test_switch_requires_new_stop_new_generation_new_decision_and_new_measurement(ready):
    policy, old = ready
    proposal = policy.propose(GRANT, {}, 1019)
    new = Actor()

    def switch(generation=5, stopped=True, assessed_ms=1021):
        policy.install(new, generation, 2, 43, stopped=stopped, assessed_ms=assessed_ms,
                       finished=lambda: 1023 * MS)

    with pytest.raises(Refused, match="GENERATION"):
        switch(stopped=False)
    policy.revoke()
    assert policy.pending is None
    with pytest.raises(Refused, match="REVOKED"):
        policy.consume(proposal, 1020 * MS, 42, 1098, 1098)
    policy.advance(1022 * MS)
    with pytest.raises(Refused, match="STOP_UNCONFIRMED"):
        switch(stopped=False)
    with pytest.raises(Refused, match="STOP_UNCONFIRMED"):
        switch(assessed_ms=1020)
    with pytest.raises(Refused, match="GENERATION"):
        switch(generation=4)
    switch()
    policy.advance(1040 * MS)
    manual = replace(GRANT, generation=5, mode=2, seq=44, issued_ms=1037, expires_ms=1117)
    proposal = policy.propose(manual, {}, 1024)
    assert policy.consume(proposal, 1041 * MS, 44, 1117, 1100) == 40
    assert len(old.calls) == len(new.calls) == 1


@pytest.mark.parametrize("seq,expires,limit,expected", [
    (42, 1098, 1044, 23), (43, 1050, 1098, 29), (46, 1100, 1052, 31),
])
def test_same_or_newer_decision_only_shortens_budget_after_inference(ready, seq, expires, limit, expected):
    policy, _ = ready
    proposal = policy.propose(GRANT, {}, 1019)
    assert policy.consume(proposal, 1020 * MS + 1, seq, expires, limit) == expected
    with pytest.raises(Refused, match="REVOKED"):
        policy.consume(proposal, 1021 * MS, seq, expires, limit)
    assert not policy.session.bound


@pytest.mark.parametrize("ns,seq,expires,limit,reason", [
    (1020 * MS, 41, 1098, 1098, "REPLAY"),
    (1020 * MS, 42, 1099, 1098, "DEADLINE"),
    (1020 * MS + 1, 42, 1098, 1043, "SHORT_LEASE"),
    (1075 * MS + 1, 43, 1150, 1150, "SHORT_LEASE"),
    (1098 * MS, 43, 1150, 1150, "EXPIRED"),
    (1020 * MS - 1, 42, 1098, 1098, "CLOCK"),
])
def test_post_inference_fault_revokes_pending_result(ready, ns, seq, expires, limit, reason):
    policy, _ = ready
    proposal = policy.propose(GRANT, {}, 1019)
    with pytest.raises(Refused, match=reason):
        policy.consume(proposal, ns, seq, expires, limit)
    assert not policy.session.bound and policy.pending is None


def test_value_identical_proposal_cannot_replace_pending_object(ready):
    policy, _ = ready
    proposal = policy.propose(GRANT, {}, 1019)
    with pytest.raises(Refused, match="REVOKED"):
        policy.consume(replace(proposal), 1021 * MS, 42, 1098, 1098)
    assert not policy.session.bound and policy.pending is None


def test_pending_proposal_cannot_be_overwritten_by_newer_permission(ready):
    policy, actor = ready
    first = policy.propose(GRANT, {}, 1019)
    policy.advance(1040 * MS)
    with pytest.raises(Refused, match="MOTION"):
        policy.propose(replace(GRANT, seq=43, issued_ms=1038), {}, 1039)
    assert len(actor.calls) == 1 and policy.pending is None and not policy.session.bound
    with pytest.raises(Refused, match="REVOKED"):
        policy.consume(first, 1040 * MS, 43, 1098, 1098)


def test_no_replacement_grant_by_deadline_retires_actor(ready):
    policy, actor = ready
    proposal = policy.propose(GRANT, {}, 1019)
    policy.consume(proposal, 1021 * MS, 42, 1098, 1098)
    with pytest.raises(Refused, match="EXPIRED"):
        policy.advance(1098 * MS)
    policy.advance(1100 * MS)
    with pytest.raises(Refused, match="UNBOUND"):
        policy.propose(replace(GRANT, seq=43, issued_ms=1099, expires_ms=1179), {}, 1099)
    assert len(actor.calls) == 1 and not policy.session.bound


@pytest.mark.parametrize("seq", [42, 45])
def test_consumed_grant_cannot_be_proposed_twice_but_sequence_gaps_are_valid(ready, seq):
    policy, actor = ready
    proposal = policy.propose(GRANT, {}, 1019)
    policy.consume(proposal, 1021 * MS, 42, 1098, 1098)
    policy.advance(1040 * MS)
    grant = replace(GRANT, seq=seq, issued_ms=1038, expires_ms=1118)
    if seq == 42:
        with pytest.raises(Refused, match="REPLAY"):
            policy.propose(grant, {}, 1039)
        assert len(actor.calls) == 1 and not policy.session.bound
    else:
        assert policy.propose(grant, {}, 1039).permit is grant
        assert len(actor.calls) == 2


@pytest.mark.parametrize("source,lease,command,scale", [
    (None, LEASE, COMMAND, 1.), ({}, LEASE, COMMAND, 1.), (sample(), None, COMMAND, 1.),
    (sample(), (1020, 1018), COMMAND, 1.), (sample(), LEASE, None, 1.),
    (sample(), LEASE, COMMAND, True), (sample(), LEASE, (COMMAND[0], False, COMMAND[2]), 1.),
    (sample(twist=[.45, False, -.1]), LEASE, COMMAND, 1.),
    (sample(received_ms=float("nan")), LEASE, COMMAND, 1.),
    (sample(issued_ms=1018.), LEASE, COMMAND, 1.), (sample(seq=True), LEASE, COMMAND, 1.),
    (sample(mode=True), LEASE, COMMAND, 1.), (sample(generation=0), LEASE, COMMAND, 1.),
    (sample(run_id=None), LEASE, COMMAND, 1.),
])
def test_bad_receiver_fields_always_raise_refused(source, lease, command, scale):
    with pytest.raises(Refused):
        matched_permit(source, lease, command, scale)


@pytest.mark.parametrize("grant", [None, replace(GRANT, seq=None), replace(GRANT, issued_ms=None),
                                  replace(GRANT, command=(0., 0., 0.))])
def test_missing_or_malformed_permit_retires_without_inference(ready, grant):
    policy, actor = ready
    with pytest.raises(Refused):
        policy.propose(grant, {}, 1019)
    assert not actor.calls and not policy.session.bound


@pytest.mark.parametrize("ns", [1020 * MS - 1, True, None, 1098 * MS])
def test_invalid_clock_or_expiry_outside_consume_discards_proposal(ready, ns):
    policy, _ = ready
    proposal = policy.propose(GRANT, {}, 1019)
    with pytest.raises(Refused, match="CLOCK|EXPIRED"):
        policy.advance(ns)
    assert policy.pending is None and not policy.session.bound
    with pytest.raises(Refused, match="REVOKED"):
        policy.consume(proposal, 1021 * MS, 42, 1098, 1098)


@pytest.mark.parametrize("limit", [True, None, float("nan"), float("inf")])
def test_malformed_original_limit_cannot_restore_budget(ready, limit):
    policy, _ = ready
    proposal = policy.propose(GRANT, {}, 1019)
    with pytest.raises(Refused, match="DEADLINE"):
        policy.consume(proposal, 1021 * MS, 42, 1098, limit)
    assert policy.pending is None and not policy.session.bound


@pytest.mark.parametrize("seq,expires,error", [(44, 1100, "REPLAY"), (45, 1101, "DEADLINE"), (45, 1100, None)])
def test_new_decision_seen_at_commit_sets_next_sequence_and_deadline(ready, seq, expires, error):
    policy, actor = ready
    proposal = policy.propose(GRANT, {}, 1019)
    policy.consume(proposal, 1021 * MS, 45, 1100, 1098)
    policy.advance(1040 * MS)
    updated = replace(GRANT, seq=seq, issued_ms=1020, expires_ms=expires)
    if error:
        with pytest.raises(Refused, match=error):
            policy.propose(updated, {}, 1039)
        assert not policy.session.bound and len(actor.calls) == 1
    else:
        assert policy.propose(updated, {}, 1039).permit is updated
        assert len(actor.calls) == 2


def test_superseded_session_result_cannot_be_committed(ready):
    policy, _ = ready
    proposal = policy.propose(GRANT, {}, 1019)
    policy.advance(1040 * MS)
    policy.session.infer(replace(GRANT, seq=43, issued_ms=1038), observed_ms=1039, state={})
    with pytest.raises(Refused, match="REVOKED"):
        policy.consume(proposal, 1041 * MS, 43, 1098, 1098)
    assert not policy.session.bound and policy.pending is None


@pytest.mark.parametrize("age,expected", [(80, 40), (97, 23), (98, None), (105, None)])
def test_observation_must_outlive_the_whole_bus_round(ready, age, expected):
    policy, _ = ready
    policy.advance(1110 * MS)
    permit = replace(GRANT, issued_ms=1109, expires_ms=1189)
    proposal = policy.propose(permit, {}, 1110-age)
    if expected is None:
        with pytest.raises(Refused, match="SHORT_LEASE"):
            policy.consume(proposal, 1110 * MS, 42, 1189, 1189)
        assert not policy.session.bound
    else:
        assert policy.consume(proposal, 1110 * MS, 42, 1189, 1189) == expected


@pytest.mark.parametrize("mode,seq,change,ttl", [
    (1, 42, TWIST, 40), (1, 43, [.4, 0., -.05], 23), (1, 42, [.4, 0., -.05], None),
    (2, 43, [.4, 0., -.05], None), (1, 43, [0., 0., 0.], None),
    (1, 43, [-.4, 0., -.05], None), (1, 43, [0., .3, 0.], None),
])
def test_decision_arriving_during_inference(mode, seq, change, ttl):
    from hn_policy.patrol import compatible_window
    if ttl is None:
        with pytest.raises(Refused, match="REVOKED"):
            compatible_window(sample(mode=mode), seq, change)
    else:
        assert compatible_window(sample(mode=mode), seq, change) == ttl


@pytest.fixture
def stopped():
    # Only the physical stop check needs the simulated drive and its clock.
    import motor_loop
    from robot_world import PERIOD
    from drive_loop import ZERO
    from policy_drive import PolicyDrive

    assert ALL == motor_loop.ALL
    d = PolicyDrive.__new__(PolicyDrive)
    d.event, d.seq = 1_000_000, 42
    d.now = d.last_sample = d.last_grid = d.event + 250*PERIOD
    d._veto = d.event, d.seq-1, d.now
    d.final_veto_reason, d.fault = "SHORT_LEASE", "POLICY_REFUSED"
    d.session = NS(control=NS(session=NS(bound=False), pending=None))
    d.monitored, d.quiet, d.hold_timed_out = True, 401, False
    d.command, d.support_failure, d.world = ZERO, "", object()
    d.halt = dict(ok=True, stop=14, accepted=41, confirmed=41, completed=250, motion_state=2,
                  failed_slot=255, detail=0, fresh_axes=ALL, fault_axes=0, local_active=True,
                  inhibited=False, brake_sent=0, brake_answered=0, brake_failed=0, catch_requested=False,
                  restart_allowed=False, support_confirmed=False)
    assert d.final_veto_stop_confirmed() and not d.still
    return d


@pytest.mark.parametrize("key,value", [
    ("ok", False), ("stop", 2), ("accepted", 42), ("confirmed", 40), ("completed", 249),
    ("motion_state", 1), ("fresh_axes", ALL-1), ("fault_axes", 1), ("local_active", False),
    ("inhibited", True), ("brake_sent", ALL), ("brake_answered", ALL), ("brake_failed", 1),
    ("failed_slot", 11), ("detail", 1), ("catch_requested", True), ("restart_allowed", True),
    ("support_confirmed", True),
])
def test_independent_support_cannot_replace_local_evidence(stopped, key, value):
    stopped.halt[key] = value
    assert stopped.stop_observation()["state"] == "SUPPORTED"
    assert not stopped.final_veto_stop_confirmed()
    del stopped.halt[key]
    assert not stopped.final_veto_stop_confirmed()


@pytest.mark.parametrize("change", [
    dict(quiet=400), dict(hold_timed_out=True), dict(support_failure="INVALID"),
    dict(last_sample=5_999_999), dict(last_grid=5_998_750), dict(now=6_020_000),
    dict(_veto=None), dict(final_veto_reason=None), dict(monitored=False),
    dict(fault="UNSUPPORTED_MOTION"), dict(command=(.3, 0., 0.)),
])
def test_local_hold_alone_cannot_certify_a_veto_stop(stopped, change):
    vars(stopped).update(change)
    assert not stopped.final_veto_stop_confirmed()


def test_pending_or_rebound_authority_is_not_terminal(stopped):
    stopped.session.control.pending = object()
    assert not stopped.final_veto_stop_confirmed()
    stopped.session.control.pending = None
    stopped.session.control.session.bound = True
    assert not stopped.final_veto_stop_confirmed()
