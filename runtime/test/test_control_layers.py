# SPDX-License-Identifier: Apache-2.0
"""Host control invariants, using only HYPER packages and in-memory ports."""
import ast
from dataclasses import replace
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from hn_patrol.control import motion_budget
from hn_policy.session import KD, KP, NOMINAL, SLOTS
from hn_runtime.feedback import DeviceFeedback, FeedbackSession
from hn_runtime.motion import MotionOwner
from hn_runtime.observation import ObservationSource, SensorSample
from hn_runtime.supervisor import ControlWindow, FinalVeto, Posture, PosturePermit, PreDispatchVeto, Supervisor


ROOT = Path(__file__).resolve().parents[2]
MS = 1_000_000
SESSION = FeedbackSession(0x82, 0x52370001, 123, 456, 1)
MOVE = (.5, 0., 0.)
ZERO = (0., 0., 0.)


def test_host_imports_without_ros_mujoco_or_test_paths(tmp_path):
    paths = [str(ROOT / name) for name in ("runtime", "policies", "ros_pkgs/hn_patrol")]
    subprocess.run([sys.executable, "-I", "-B", "-c", """
import sys
sys.path[:0] = sys.argv[1:]
from hn_runtime.supervisor import Supervisor
from hn_runtime.motion import MotionOwner
from hn_patrol.sim_mission import drawn_patrol
assert not set(sys.modules).intersection(('rclpy', 'mujoco', 'hn_gateway', 'joint_ranges'))
""", *paths], check=True, cwd=tmp_path)


def imports(path):
    for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.Import):
            yield from (alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and not node.level:
            yield node.module


def test_layer_dependencies():
    patrol = ROOT / "ros_pkgs/hn_patrol/hn_patrol"
    gateway = ROOT / "ros_pkgs/hn_gateway/hn_gateway"
    for folder, allowed in ((ROOT / "policies/hn_policy", {"numpy", "yaml", "hn_policy"}),
                            (ROOT / "runtime/hn_runtime", {"numpy", "hn_policy", "hn_runtime"})):
        for path in folder.glob("*.py"):
            for name in imports(path):
                if path.name == "supervisor.py" and name == "hn_patrol.control":
                    continue
                assert name.split(".")[0] in sys.stdlib_module_names | allowed, (path, name)
    for name in ("control", "engine", "queue", "corridor", "patrol_scan"):
        for module in imports(patrol / (name + ".py")):
            assert module.split(".")[0] in sys.stdlib_module_names | {"numpy", "hn_patrol"}, module
    for name in ("video_gateway", "patrol_gateway"):
        assert not any(module.startswith(("hn_patrol.corridor", "hn_patrol.patrol_scan", "hn_patrol.sim_mission"))
                       for module in imports(gateway / (name + ".py")))


class Sensors:
    def reset(self):
        pass

    def read(self, now):
        return SensorSample(now, np.eye(3), np.zeros(3), np.zeros(3), .3, np.zeros(187), 1)


class Actor:
    joints, hardware_revision, kp, kd = SLOTS, "v1", KP, KD

    def reset(self):
        self.calls = 0

    def act(self, state):
        self.calls += 1
        assert tuple(state["command"]) == MOVE
        return np.array(NOMINAL)


def tick(host, seq, commit=None, dispatch=None, quiet=401, *, connected=True, inhibited=False,
         permit=True, change_feedback=None, session=SESSION, received=None):
    now = 1000 + 20 * (seq - 1)
    moving = commit is not None
    command = MOVE if moving else ZERO
    received = command if received is None else received
    sample = dict(run_id=7, generation=1, seq=seq, mode=1, retired=False,
                  issued_ms=now-4, expires_ms=now+70, received_ms=now-2,
                  twist=list(received), velocity=list(received))
    window = ControlWindow(start_ns=now*MS, run_id=7, generation=1, intent_generation=1,
                           connected=connected, canceling=not connected, deadline_ms=now+250, manual=0,
                           manual_until_ms=0, limit_ms=now+70, source_ms=(now-5,)*3,
                           lease=(now, now-4, now+70), authorized=received, session=session)
    feedback = DeviceFeedback(now-20, now-18, seq-1, NOMINAL, (0.,)*12, (0.,)*12, None, None, session)
    if change_feedback:
        feedback = replace(feedback, **change_feedback)
    if permit is True:
        permit = None if moving else PosturePermit(seq, Posture.SIM_BOOTSTRAP if seq == 1 else Posture.HOLD, session)
    host.cycle(window, feedback if seq > 1 else None, seq=seq, receiver=sample if seq > 1 and connected else None,
               command=command, scale=1., stopped=not moving, quiet=quiet, inhibited=inhibited, posture=permit,
               finished=lambda: (now+1)*MS, commit=commit, dispatch=dispatch or (lambda *args: None))


@pytest.fixture
def host():
    control = Supervisor(ObservationSource(Sensors(), start_us=1_000_000), lambda mode: Actor(), session=SESSION)
    for seq in range(1, 4):
        tick(control, seq)
    assert control.control.session.bound and not control.actor.calls
    return control


def send_once(sample, send):
    send(1063*MS, sample["seq"], sample["expires_ms"], MOVE)


def test_new_owner_waits_for_feedback_after_install_then_requires_a_new_read():
    control = Supervisor(ObservationSource(Sensors(), start_us=1_000_000), lambda _: Actor(), session=SESSION)
    tick(control, 1)
    tick(control, 2)
    assert control.needs_feedback_round(1) and not control.needs_feedback_round(2)
    # A valid grant can arrive before the first post-install IF-12 reply.
    sent = []
    tick(control, 3, received=MOVE, dispatch=lambda ttl, pos: sent.append(ttl))
    assert sent == [40] and not control.actor.calls and not control.needs_feedback_round(1)
    assert "grant_seq" not in control.receipt
    tick(control, 4, commit=send_once)
    assert control.actor.calls == 1 and control.receipt["grant_seq"] == 4
    assert control.receipt["observed_ms"] * MS > control.control.ready_ns


def test_bypassing_post_install_hold_still_refuses_old_observation():
    control = Supervisor(ObservationSource(Sensors(), start_us=1_000_000), lambda _: Actor(), session=SESSION)
    tick(control, 1)
    tick(control, 2)
    with pytest.raises(ValueError, match="OBSERVATION"):
        tick(control, 3, commit=lambda *_: pytest.fail("stale observation reached dispatch"))
    assert not control.actor.calls


@pytest.mark.parametrize("inhibited,permit", [
    (True, None), (True, PosturePermit(1, Posture.SIM_BOOTSTRAP, SESSION)), (False, None),
    (False, PosturePermit(1, Posture.HOLD, SESSION)), (False, PosturePermit(2, Posture.SIM_BOOTSTRAP, SESSION)),
])
def test_no_implicit_first_pose_or_boot_retry(inhibited, permit):
    host = Supervisor(ObservationSource(Sensors(), start_us=1_000_000), lambda _: pytest.fail("installed"), session=SESSION)
    calls = []
    with pytest.raises(ValueError, match="INHIBITED|POSTURE_DENIED"):
        tick(host, 1, connected=False, inhibited=inhibited, permit=permit, dispatch=lambda *a: calls.append(a))
    with pytest.raises(ValueError, match="INHIBITED"):
        tick(host, 1, dispatch=lambda *a: calls.append(a))
    assert not calls


@pytest.mark.parametrize("kwargs", [
    dict(inhibited=True), dict(permit=None), dict(permit=PosturePermit(3, Posture.HOLD, SESSION)),
    dict(permit=PosturePermit(4, Posture.SIM_BOOTSTRAP, SESSION)),
    dict(change_feedback=dict(sample_ms=1020)), dict(change_feedback=dict(status_ms=1060)),
    dict(change_feedback=dict(status_ms=1040.5)),
    dict(change_feedback=dict(dq=(float("inf"),)*12)), dict(change_feedback=dict(tau=(0.,)*11)),
])
def test_standing_also_requires_authority_and_current_complete_feedback(host, kwargs):
    with pytest.raises(ValueError, match="INHIBITED|POSTURE_DENIED|stale joint"):
        tick(host, 4, dispatch=lambda *a: pytest.fail("pose emitted"), **kwargs)
    assert not host.control.session.bound and not host.actor.calls


def test_local_stop_support_survives_loss_of_receiver_but_cannot_restart(host):
    tick(host, 4, send_once)
    host.request_hold()
    calls = []
    for seq in (5, 6):
        tick(host, seq, connected=False, dispatch=lambda *args: calls.append(args))
    assert len(calls) == 2 and all(ttl == 40 and len(q) == 12 for ttl, q in calls)
    with pytest.raises(ValueError, match="WALK_INHIBITED"):
        tick(host, 7, send_once, lambda *args: pytest.fail("walk after hold"))
    assert host.actor.calls == 1 and not host.control.session.bound


def test_used_posture_round_cannot_be_replayed(host):
    with pytest.raises(ValueError, match="ROUND"):
        tick(host, 3, dispatch=lambda *args: pytest.fail("duplicate dispatch"))


@pytest.mark.parametrize("rotation", [
    np.diag([0., 0., 1.]), np.diag([1., -1., 1.]), np.diag([2., .5, 1.]),
    np.eye(3) + np.eye(3, k=1)*.01, np.full((3, 3), np.nan), np.eye(2),
])
def test_corrupt_rotation_cannot_reach_actor_or_dispatch(host, monkeypatch, rotation):
    sample = Sensors().read(1_060_000)
    monkeypatch.setattr(Sensors, "read", lambda self, now: replace(
        sample, world_from_body=rotation, linear_world=np.array([2., 0., 0.])))
    with pytest.raises(ValueError, match="invalid body rotation"):
        tick(host, 4, send_once, lambda *a: pytest.fail("unsafe target"))
    assert not host.actor.calls and not host.source.stamps and not host.control.session.bound


def test_rotated_float32_measurement_is_accepted(host, monkeypatch):
    rotation = np.array([[.7071068, -.7071068, 0], [.7071068, .7071068, 0], [0, 0, 1]], np.float32)
    sample = replace(Sensors().read(1_060_000), world_from_body=rotation)
    monkeypatch.setattr(Sensors, "read", lambda self, now: sample)
    tick(host, 4, send_once)
    assert host.actor.calls == 1 and host.receipt["if12_seq"] == 4


def test_receiver_must_cover_dispatch_and_callback_expires(host):
    calls = []
    callbacks = []

    def commit(sample, send):
        callbacks.append(send)
        send_once(sample, send)
        assert len(calls) == 1
        with pytest.raises(ValueError, match="COMMIT_CLOSED"):
            send_once(sample, send)

    tick(host, 4, commit, lambda ttl, q: calls.append((ttl, q)))
    assert host.actor.calls == 1 and calls == [(40, tuple(np.float32(NOMINAL)))]
    with pytest.raises(ValueError, match="COMMIT_CLOSED"):
        callbacks[0](1064*MS, 4, 1130, MOVE)
    assert len(calls) == 1


def test_skipped_dispatch_retires_proposal_and_closes_callback(host):
    callbacks = []
    with pytest.raises(ValueError, match="NOT_SENT"):
        tick(host, 4, lambda sample, send: callbacks.append(send))
    with pytest.raises(ValueError, match="COMMIT_CLOSED"):
        callbacks[0](1063*MS, 4, 1130, MOVE)
    assert not host.control.session.bound and not host.source.stamps


@pytest.mark.parametrize("when", ["before", "during", "after"])
def test_only_pre_dispatch_receiver_veto_is_a_handover(host, when):
    calls = []

    def commit(sample, send):
        if when != "before":
            send_once(sample, send)
        raise ValueError("REVOKED")

    def dispatch(ttl, q):
        calls.append(ttl)
        if when == "during":
            raise ValueError("REVOKED")

    with pytest.raises(ValueError, match="REVOKED") as refusal:
        tick(host, 4, commit, dispatch)
    assert isinstance(refusal.value, FinalVeto) == (when == "before")
    if when == "before":
        assert host.receipt["veto"]["attempt"] is None
    else:
        assert "veto" not in host.receipt
    assert calls == ([] if when == "before" else [40])
    assert not host.control.session.bound and not host.source.stamps


@pytest.mark.parametrize("extra_ns", [0, 1])
def test_last_eligible_nanosecond_and_first_refused_tick(host, extra_ns):
    calls = []
    at = 1107*MS + extra_ns  # original limit 1130 ms

    def commit(sample, send):
        send(at, sample["seq"], sample["expires_ms"], MOVE)

    def dispatch(ttl, position):
        calls.append(ttl)

    if not extra_ns:
        tick(host, 4, commit, dispatch)
        assert calls == [23] and host.receipt["commit_ns"] == at and "veto" not in host.receipt
        return
    with pytest.raises(FinalVeto, match="SHORT_LEASE"):
        tick(host, 4, commit, dispatch)
    assert not calls and not host.control.session.bound and host.control.pending is None
    assert host.receipt["veto"]["attempt"] == dict(ns=at, seq=4, expires_ms=1130)
    assert not {"grant_seq", "commit_ns", "if12_seq"}.intersection(host.receipt)
    with pytest.raises(ValueError, match="INHIBITED"):
        tick(host, 5, dispatch=dispatch)
    assert not calls


def test_dispatch_error_cannot_present_as_a_predispatch_veto(host):
    def uncertain(*args):
        raise FinalVeto("REVOKED")

    with pytest.raises(ValueError, match="DISPATCH_UNCERTAIN") as refusal:
        tick(host, 4, send_once, uncertain)
    assert not isinstance(refusal.value, FinalVeto) and "veto" not in host.receipt
    assert not host.control.session.bound


@pytest.mark.parametrize("key", ["host_boot", "mcu_boot", "generation"])
def test_boot_rejects_foreign_window_or_posture_even_at_same_clock_and_sequence(key):
    old = replace(SESSION, **{key: getattr(SESSION, key) + 1})
    for overrides, reason in ((dict(session=old), "DEVICE_SESSION"),
                              (dict(permit=PosturePermit(1, Posture.SIM_BOOTSTRAP, old)), "POSTURE_DENIED")):
        host = Supervisor(ObservationSource(Sensors(), start_us=1_000_000), lambda _: None, session=SESSION)
        with pytest.raises(ValueError, match=reason):
            tick(host, 1, dispatch=lambda *_: pytest.fail("old approval dispatched"), **overrides)
        with pytest.raises(ValueError, match="INHIBITED"):
            tick(host, 1, dispatch=lambda *_: pytest.fail("retried"))


def test_short_dwell_cannot_install_an_actor():
    host = Supervisor(ObservationSource(Sensors(), start_us=1_000_000), lambda mode: pytest.fail("installed"), session=SESSION)
    tick(host, 1)
    with pytest.raises(ValueError, match="STOP_UNCONFIRMED"):
        tick(host, 2, quiet=400)


def test_teleop_owner_cannot_be_reused_for_auto():
    owner = MotionOwner()
    limits = dict(stopped=True, allow_turn=True, allow_lateral=True, inhibited=False)
    assert owner.admit(MOVE, 1, manual=True, **limits)
    assert not owner.admit(ZERO, 0, manual=False, **limits)
    with pytest.raises(ValueError, match="UNSUPPORTED_MOTION"):
        owner.admit(MOVE, 1, manual=False, **limits)
    assert owner.admit(MOVE, 2, manual=False, **limits)


@pytest.mark.parametrize("late,age,ttl", [(0, 99, 23), (1, 99, 0), (0, 100, 0)])
def test_motion_budget_does_not_round_up_remaining_time(late, age, ttl):
    assert motion_budget(1000*MS + late, (1000-age,)*3, lease_ms=1070, operator_ms=1080,
                         motion_ms=1060, manual_ms=1023) == (1023, ttl)


def test_auto_reversal_requires_rest_and_a_new_generation():
    # W3 approach. A concurrent yaw correction does not permit a change of direction.
    owner = MotionOwner()
    limits = dict(manual=False, allow_turn=True, allow_lateral=True, inhibited=False)
    forward = (.04, 0., .779)
    reverse = (-.04, 0., -.784)
    assert owner.admit(forward, 6, stopped=True, **limits)
    for generation, stopped in ((6, False), (6, True), (7, False)):
        with pytest.raises(ValueError, match="UNSUPPORTED_MOTION"):
            owner.admit(reverse, generation, stopped=stopped, **limits)
        assert (owner.generation, owner.direction) == (6, 1)
    assert owner.admit(reverse, 7, stopped=True, **limits)


@pytest.mark.parametrize("commit", [None, send_once])
@pytest.mark.parametrize("change", [dict(mcu_boot=789), dict(host_boot=321), dict(generation=2)])
def test_decoded_feedback_cannot_cross_a_boot_boundary(host, commit, change):
    stale = replace(SESSION, **change)
    with pytest.raises(ValueError, match="FEEDBACK_SESSION"):
        tick(host, 4, commit, lambda *a: pytest.fail("stale measurement dispatched"),
             change_feedback=dict(session=stale))
    assert not host.actor.calls and not host.control.session.bound


@pytest.mark.parametrize("bad,reason", [(np.full(12, 100.), "TARGET_LIMIT"),
                                         (np.full(12, np.nan), "NONFINITE"), (np.zeros(11), "AXES")])
def test_invalid_actor_target_is_retired_before_commit(host, bad, reason):
    host.actor.act = lambda state: bad
    forbidden = lambda *args: pytest.fail("invalid actor target reached commit or dispatch")
    with pytest.raises(PreDispatchVeto, match=reason):
        tick(host, 4, forbidden, forbidden)
    assert host.receipt["veto"] == dict(stage="target", reason=reason)
    assert not {"grant_seq", "commit_ns", "if12_seq"}.intersection(host.receipt)
    assert not host.control.session.bound and host.control.pending is None
    with pytest.raises(ValueError, match="INHIBITED"):
        tick(host, 5, forbidden, forbidden)


def test_actor_error_text_cannot_supply_a_veto(host):
    def fail(state):
        raise ValueError("TARGET_LIMIT")
    host.actor.act = fail
    with pytest.raises(ValueError, match="INFERENCE"):
        tick(host, 4, lambda *args: pytest.fail("unexpected commit"))
    assert "veto" not in host.receipt
