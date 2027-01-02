# SPDX-License-Identifier: Apache-2.0
"""Policy, grant and support checks with synthetic samples and no transport."""
from types import SimpleNamespace

import numpy as np
import pytest

import drive_loop as loop
from hn_policy.session import NOMINAL, Refused
from robot_world import PERIOD, START, STEP
from drive_loop import ZERO, Drive, StraightTrot


FORWARD, REVERSE = (.3, 0., 0.), (-.3, 0., 0.)


def sample(us, *, feet=15, v=None, dq=None, q=NOMINAL, internal=False, contact=False):
    return (us, (0., 0., .33, 1., 0., 0., 0.), np.zeros(6) if v is None else v,
            q, np.zeros(12) if dq is None else dq, None, None, internal, contact, feet)


@pytest.fixture
def drive(monkeypatch):
    # Spy on admission while leaving the actual M21 session and M26 actor in place.
    world = SimpleNamespace(samples=[], grants=[], feet=15)
    world.advance = lambda end: world.samples.extend(
        sample(t, feet=world.feet) for t in range(end-PERIOD+STEP, end+1, STEP))
    monkeypatch.setattr(loop, "StopWorld", lambda *a, **kw: world)
    monkeypatch.setattr(loop, "exchange", lambda w, call, now, fault: (now+320, {"stop": 0}))

    def call(op, now, *args):
        if op == "boot":
            return dict(ok=True)
        if op == "begin":
            seq, issued, expires, *position = args
            world.grants.append((seq, issued, expires, position))
            return dict(ok=True, accepted=seq, deadline_ms=expires//1000-2)
        if op == "send":
            return dict(tx={})
        assert op == "report"
        seq = len(world.grants)
        return dict(ok=True, valid=bool(seq), confirmed=seq, applied=seq, sample_ms=now//1000, dq=[0]*12)

    return Drive(None, None, None, call)


@pytest.fixture
def ready(drive):
    for _ in range(26):
        drive.step(ZERO, 0, False, 40, 1.)
    assert drive.still
    drive.world.initial = len(drive.world.grants)
    return drive


@pytest.mark.parametrize("movement", [
    dict(feet=7), dict(v=[.012, .016, 0., 0., 0., 0.]), dict(v=[0., 0., -.02, 0., 0., 0.]),
    dict(v=[0., 0., 0., .05, 0., 0.]), dict(v=[0., 0., 0., 0., -.05, 0.]),
    dict(v=[0., 0., 0., 0., 0., .05]), dict(dq=[0.]*11 + [-.02001]),
])
def test_still_requires_uninterrupted_support_and_joints(movement, drive):
    drive._observe(sample(START + i*STEP) for i in range(1, 401))
    drive._observe([sample(START + 400*STEP + 43)])
    assert drive.quiet == 400 and not drive.still
    drive._observe([sample(START + 401*STEP, dq=[.02]*12)])
    assert drive.still
    drive._observe([sample(START + 402*STEP, **movement)])
    assert not drive.still and drive.quiet == 0
    drive._observe(sample(START + i*STEP) for i in range(403, 803))
    assert not drive.still


@pytest.mark.parametrize("hazard", [dict(internal=True), dict(contact=True), dict(q=(*NOMINAL[:-1], -.89))])
def test_off_grid_hazard_survives_later_quiet_samples(drive, hazard):
    drive._observe([sample(START+43, **hazard)])
    drive._observe(sample(START + i*STEP) for i in range(1, 402))
    assert drive.quiet == 401 and drive.fault == "PHYSICAL_LIMIT" and not drive.still


def test_bootstrap_requires_zero_and_a_measured_stop(drive):
    actor = StraightTrot()
    actor.reset()
    with pytest.raises(ValueError, match="nonzero bootstrap"):
        actor.act(dict(command=FORWARD))
    drive.step(FORWARD, 1, False, 40, 1.)
    assert drive.command == ZERO and drive.fault == "UNSUPPORTED_MOTION"
    assert drive.first is None
    assert drive.world.grants[0][3] == pytest.approx(NOMINAL)


@pytest.mark.parametrize("command,thigh,calf", [(FORWARD, .19, .30), (REVERSE, -.33, .12)])
@pytest.mark.parametrize("scale", [.7, 1.])
def test_signed_trot_at_full_ramp_and_dwell(command, thigh, calf, scale):
    actor = StraightTrot()
    actor.reset()
    assert actor.act(dict(command=ZERO)) == pytest.approx(NOMINAL)
    for _ in range(51):
        target = actor.act(dict(command=command, dq=np.zeros(12), stride_scale=scale))
    # At 1 s the 3 Hz wave is at its peak on both diagonal pairs.
    assert target[1:3] - NOMINAL[1:3] == pytest.approx([thigh*scale, calf*scale])
    assert target[5] - NOMINAL[5] == pytest.approx(-calf*scale)
    assert target[0::3] == pytest.approx(NOMINAL[0::3])
    for _ in range(10):
        target = actor.act(dict(command=ZERO, dq=np.zeros(12)))
    assert target == pytest.approx(NOMINAL)
    assert actor.act(dict(command=command, dq=np.zeros(12), stride_scale=scale)) == pytest.approx(NOMINAL)


@pytest.mark.parametrize("scale", [0., .6, 1.01, float("nan")])
def test_invalid_stride_cannot_reach_firmware(ready, scale):
    with pytest.raises(Refused, match="INFERENCE"):
        ready.step(FORWARD, 1, False, 40, scale)
    assert not ready.session.bound and len(ready.world.grants) == ready.world.initial


@pytest.mark.parametrize("command,generation", [
    (FORWARD, 0), (FORWARD, 1), (REVERSE, 2), (REVERSE, 3), (FORWARD, 3),
    ((0., 0., .2), 2), ((.3, .1, 0.), 2), ((.3, 0., -1.01), 2),
])
def test_unsupported_command_latches_hold_before_new_motion(ready, command, generation):
    ready.step(FORWARD, 2, False, 40, 1.)
    assert not ready.still
    ready.step(command, generation, False, 40, 1.)
    assert ready.command == ZERO and ready.fault == "UNSUPPORTED_MOTION"
    assert ready.event == ready.now - PERIOD and ready.direction == 1 and ready.generation == 2
    with pytest.raises(ValueError, match="terminal hold"):
        ready.step(FORWARD, 2, False, 40, 1.)
    assert len(ready.world.grants) == ready.world.initial + 2


def test_dwell_allows_new_generation_after_support_but_terminal_hold_never_reopens(ready):
    ready.step(FORWARD, 1, False, 40, 1.)
    ready.world.feet = 3
    ready.step(ZERO, 0, False, 40, 1.)
    assert not ready.still and ready.event is None
    ready.world.feet = 15
    for _ in range(26):
        ready.step(ZERO, 0, False, 40, 1.)
    assert ready.still
    ready.step(REVERSE, 2, False, 40, 1.)
    assert ready.command == REVERSE and ready.direction == -1 and not ready.fault
    stop = ready.now
    ready.step(REVERSE, 2, True, 40, 1.)
    ready.step(ZERO, 0, True, 40, 1.)
    assert ready.command == ZERO and ready.event == stop
    with pytest.raises(ValueError, match="terminal hold"):
        ready.step(FORWARD, 3, False, 40, 1.)


@pytest.mark.parametrize("ttl", [22, 41])
def test_out_of_range_lease_never_dispatched(ready, ttl):
    with pytest.raises(ValueError, match="original lease"):
        ready.step(FORWARD, 1, False, ttl, 1.)
    assert len(ready.world.grants) == ready.world.initial


@pytest.mark.parametrize("ttl", [23, 40])
def test_original_expiry_and_no_renewal_after_deadline(ready, ttl):
    now = ready.now
    ready.step(FORWARD, 1, False, ttl, 1.)
    assert ready.world.grants[-1][1:3] == (now, now+ttl*1000)
    ready.now = now + ttl*1000
    with pytest.raises(Refused, match="EXPIRED"):
        ready.step(FORWARD, 1, False, 40, 1.)
    assert not ready.session.bound and len(ready.world.grants) == ready.world.initial + 1


def test_lost_feedback_blocks_the_next_command(ready):
    ready.report["confirmed"] = 0
    with pytest.raises(ValueError, match="12-axis feedback"):
        ready.step(FORWARD, 1, False, 40, 1.)
    assert len(ready.world.grants) == ready.world.initial


def test_crc_emergency_retires_session_and_forbids_new_grants(ready, monkeypatch):
    monkeypatch.setattr(loop, "exchange", lambda w, call, now, fault: (now+320, {"stop": 12 if fault else 0}))
    monkeypatch.setattr(loop, "emergency", lambda w, call, end, kind, reply, lost: dict(reply, reason=kind))
    ready.crc = True
    for _ in range(61):
        ready.step(FORWARD, 1, False, 40, 1.)
    assert ready.event - ready.first == 1_200_000
    assert ready.fault == "MOTOR_CRC" and ready.halt == dict(stop=12, reason="crc")
    assert not ready.session.bound
    ready.step(ZERO, 0, True, 40, 1.)
    assert not ready.still and ready.state == "FAULT"
    with pytest.raises(ValueError, match="terminal hold"):
        ready.step(REVERSE, 2, False, 40, 1.)
    assert len(ready.world.grants) == ready.world.initial + 61


@pytest.mark.parametrize("offset", [0, 2])
def test_missing_or_duplicate_grid_latches_observer_fault(drive, offset):
    drive._observe(sample(START+i*STEP) for i in range(1, 402))
    assert drive.still
    drive._observe([sample(START+(401+offset)*STEP)])
    assert not drive.still and drive.fault == "SUPPORT_INVALID"


@pytest.mark.parametrize("index,bad", [
    (0, np.nan), (0, START+400*STEP-12), (0, START+400*STEP+.5),
    (1, (0., 0., .33, 0., 0., 0., 0.)), (1, (np.nan, 0., .33, 1., 0., 0., 0.)),
    (2, [0.]*5), (2, [np.inf]*6), (3, (*NOMINAL[:-1], np.nan)), (3, NOMINAL[:-1]),
    (4, [np.nan]*12), (4, [0.]*11), (9, 16),
])
def test_invalid_support_is_latched_even_between_grid_samples(drive, index, bad):
    drive._observe(sample(START+i*STEP) for i in range(1, 401))
    broken = list(sample(START+400*STEP+43))
    broken[index] = bad
    drive._observe([broken, sample(START+401*STEP)])
    assert drive.fault == "SUPPORT_INVALID" and not drive.still
    drive._observe(sample(START+i*STEP) for i in range(402, 820))
    assert drive.support_failure == "INVALID" and not drive.still


def test_joint_nan_prevents_the_first_stop_confirmation(drive):
    drive._observe(sample(START+i*STEP) for i in range(1, 401))
    drive._observe([sample(START+401*STEP, q=(*NOMINAL[:-1], np.nan))])
    assert drive.quiet == 0 and drive.fault == "SUPPORT_INVALID" and not drive.still


def test_independent_support_never_authorizes_movement(ready):
    ready.halt = dict(brake_answered=0x7ff, accepted=31, confirmed=30)
    ready.event, ready.fault = ready.now, "MOTOR_CRC"
    ready.quiet = 0
    assert ready.stop_observation()["state"] == "PENDING"
    ready._observe(sample(ready.now+i*STEP) for i in range(1, 402))
    obs = ready.stop_observation()
    assert obs["state"] == "SUPPORTED" and obs["brake_axes"] == 11
    assert obs["accepted"] == 31 and obs["confirmed"] == 30
    assert not ready.still and not obs["restart_allowed"]
    ready._observe([sample(ready.now+402*STEP, contact=True)])
    ready._observe(sample(ready.now+i*STEP) for i in range(403, 805))
    assert ready.stop_observation()["state"] == "UNSAFE"
    assert ready.fault == "MOTOR_CRC" and not ready.still


@pytest.fixture
def fault_hold(ready):
    from test_policy_observation import feedback

    ready.step(FORWARD, 2, False, 40, 1.)
    ready.step(REVERSE, 2, False, 40, 1.)
    # Hold the synthetic body stationary for the full five-second window.
    for _ in range(249):
        ready.step(ZERO, 0, True, 40, 1.)
    ready.report = feedback(ready.seq + 1)
    assert ready.fault_hold_settled() and not ready.still and ready.state == "FAULT"
    return ready


@pytest.mark.parametrize("change", [
    dict(quiet=400), dict(command=FORWARD), dict(halt={"stop": 12}),
    dict(fault="MOTOR_CRC"), dict(support_failure="UNSAFE"), dict(support_failure="INVALID"),
    dict(last_sample=0), dict(last_grid=0), dict(event=None),
])
def test_fault_quiescence_never_substitutes_for_health(fault_hold, change):
    fault_hold.__dict__.update(change)
    assert not fault_hold.fault_hold_settled() and not fault_hold.still


@pytest.mark.parametrize("change", [
    dict(valid=False), dict(answered=4094), dict(confirmed=0), dict(sample_ms=0),
    dict(if12=[]), dict(faults=1), dict(dq=[0.]*12),
])
def test_fault_quiescence_needs_independent_current_feedback(fault_hold, change):
    fault_hold.report.update(change)
    assert not fault_hold.fault_hold_settled() and not fault_hold.still


def test_fault_hold_needs_five_seconds_and_does_not_restore_authority(fault_hold):
    d = fault_hold
    d.event += 1
    assert not d.fault_hold_settled()
    d.event -= 1
    assert d.fault_hold_settled()
    with pytest.raises(ValueError, match="terminal hold"):
        d.step(REVERSE, 3, False, 40, 1.)


@pytest.mark.parametrize("change", [
    dict(source_ms=()), dict(source_ms=(1000,)), dict(source_ms=(1000,)*2), dict(source_ms=(1000,)*4),
    dict(source_ms=(0, 999, 999)), dict(source_ms=(1000, 880, 999)), dict(source_ms=(1000, 999, 1001)),
    dict(source_ms=(1000, 999., 999)), dict(source_ms=None), dict(command=FORWARD),
    dict(command=[]), dict(command=(0., 0., None)), dict(goal={"id": "W3"}),
    dict(active=True), dict(canceling=True), dict(stop_confirmed=False),
])
def test_shutdown_needs_three_current_sources_and_released_motion(change):
    from hn_patrol.control import stationary_and_released

    inputs = dict(source_ms=(881, 999, 1000), now_ms=1000, command=ZERO, goal=None,
                  active=False, canceling=False, stop_confirmed=True)
    assert stationary_and_released(**inputs)
    assert not stationary_and_released(**(inputs | change))
