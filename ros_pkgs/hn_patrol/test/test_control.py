# SPDX-License-Identifier: Apache-2.0
"""Exercise the real SIM adapters against inert message objects. No ROS runtime."""
import runpy
import sys
from threading import Lock
from types import SimpleNamespace as Fields

import numpy as np
import pytest

from hn_patrol import control
from hn_patrol.velocity_lease import VelocityLease
from test_velocity_lease import SPEED, decision


@pytest.mark.parametrize("key,velocity", [
    ("w", SPEED), ("KeyW", SPEED), ("ArrowUp", SPEED), ("S", (-.35, 0., 0.)),
    ("KeyA", (0., .30, 0.)), ("D", (0., -.30, 0.)),
    ("KeyZ", (0., 0., .60)), ("x", (0., 0., -.60)),
])
def test_keypad_and_keyboard_match(key, velocity):
    assert control.keyboard({key}, deadman=True) == (True, velocity)
    assert control.keyboard(key, deadman=False) == (False, control.stop())


@pytest.mark.parametrize("keys", [(), ["w", "s"], {"ArrowLeft", "d"}, ["Z", "X"],
                                  ["W", "A"], "unknown", None, [1]])
def test_ambiguous_input_withdraws_deadman(keys):
    assert control.keyboard(keys, deadman=True) == (False, control.stop())


@pytest.mark.parametrize("args", [(True,), ("1",), (1.01,), (.8, .8), (0., float("nan")),
                                  (0., 0., float("inf")), (0., 0., -1.51)])
def test_invalid_velocities_are_not_clipped(args):
    with pytest.raises(ValueError):
        control.move(*args)


def test_body_conventions_and_manual_reduction():
    assert control.forward() == control.move(.45) == SPEED
    assert control.move(.6, -.8, 1.5) == (.6, -.8, 1.5)
    assert control.keyboard("S", deadman=True, speed=.2) == (True, (-.2, 0., 0.))
    with pytest.raises(ValueError):
        control.forward(-.1)
    for speed in (0., -.1, .46, float("nan"), True):
        assert control.keyboard("W", deadman=True, speed=speed) == (False, control.stop())


@pytest.fixture
def adapters(monkeypatch):
    class Request(Fields):
        TELEOP = 6

        def __init__(self, **kwargs):
            super().__init__(twist=Fields(linear=Fields(), angular=Fields()), **kwargs)

    for path, members in {
        "action_msgs.msg": ["GoalStatus"], "diagnostic_msgs.msg": ["DiagnosticArray"],
        "geometry_msgs.msg": ["PoseStamped"], "hn_interfaces.msg": ["RobotState", "RunTarget", "Validity"],
        "nav2_msgs.action": ["FollowPath"], "nav_msgs.msg": ["Path"], "rclpy.action": ["ActionClient"],
        "sim_nav": ["SimNav"],
    }.items():
        monkeypatch.setitem(sys.modules, path, Fields(**dict.fromkeys(members, object)))
    monkeypatch.setitem(sys.modules, "hn_sim_interfaces.msg", Fields(Motion=object, Request=Request))
    driver = runpy.run_module("hn_patrol.ros_nav")["PatrolNav"]
    receiver = runpy.run_module("hn_patrol.guarded_sim_nav")["GuardedSimNav"]
    return driver, receiver


def test_adapter_preserves_generation_issue_time_and_release(adapters):
    driver, _ = adapters
    sent = []
    d = object.__new__(driver)
    d.requests, d.run, d.gen, d.seq = Fields(publish=sent.append), 41, 8, 23
    assert not d.teleop_keys("W", deadman=True, generation=7, issued_ms=1000)
    assert not sent
    with pytest.raises(ValueError):
        d.teleop_keys("W", deadman=True, generation=8, issued_ms=None)
    for keys, pressed in [((), False), ("W", True), ({"W", "S"}, True), ("W", False)]:
        assert d.teleop_keys(keys, deadman=pressed, generation=8, issued_ms=1000+len(sent))
    assert [(r.seq, r.issued_ms) for r in sent] == [(24+i, 1000+i) for i in range(4)]
    assert all((r.kind, r.run_id, r.generation) == (6, 41, 8) for r in sent)
    assert [r.deadman for r in sent] == [False, True, False, False]
    assert [r.twist.linear.x for r in sent] == [0., .45, 0., 0.]


@pytest.mark.parametrize("mode", [1, 2], ids=["AUTO", "TELEOP"])
def test_both_owners_call_forward_only_with_exact_live_grant(adapters, monkeypatch, mode):
    _, receiver = adapters
    nav = object.__new__(receiver)
    nav._lock, nav._closed = Lock(), False
    nav._cmd, nav._cmd_wall = np.array(SPEED), 1.001
    nav.lease = VelocityLease(41)
    now = 1002
    monkeypatch.setitem(receiver.command_with_generation.__globals__, "time",
                        Fields(monotonic_ns=lambda: now * 1_000_000))
    calls = []
    forward = control.forward
    monkeypatch.setattr(control, "forward", lambda v: calls.append(v) or forward(v))
    assert not nav.command().any()  # Twist alone
    nav.lease.observe(decision(mode=mode), now)
    nav._cmd[0] = float(np.float32(.45))  # Equal after rounding alone is insufficient.
    assert not nav.command().any() and not calls
    nav._cmd[0] = .45
    velocity, stamp, issued, expiry, generation = nav.command_with_generation()
    assert calls == [.45] and (stamp, issued, expiry, generation) == (1002, 1000, 1080, 1)
    assert velocity.dtype == np.float32 and np.array_equal(velocity, np.asarray(SPEED, np.float32))
    nav._closed = True
    assert not nav.command().any()
    nav._closed = False
    now = 1080
    nav._cmd_wall = 1.080
    assert not nav.command().any() and nav.lease.retired and calls == [.45]


def test_revoke_cannot_be_reversed_by_new_twist_or_same_owner():
    lease = VelocityLease(41)
    lease.observe(decision(mode=2), 1000)
    assert control.policy_input(lease, SPEED, 1000, 1001, closed=False) == SPEED
    lease.observe(decision(seq=2, mode=0, active=False), 1002)
    lease.observe(decision(seq=3, mode=2, issued_ms=1003), 1003)
    assert control.policy_input(lease, SPEED, 1003, 1004, closed=False) == control.stop()


@pytest.mark.parametrize("event", ["live", "newer", "withdraw", "zero", "replaced", "closed"])
def test_commit_serializes_revocation_with_the_original_twist(adapters, monkeypatch, event):
    _, receiver = adapters
    nav = object.__new__(receiver)
    nav._lock, nav._closed = Lock(), False
    nav._cmd, nav._cmd_wall = np.array(SPEED), 1.001
    nav.lease = VelocityLease(41)
    monkeypatch.setitem(receiver.command_with_generation.__globals__, "time",
                        Fields(monotonic_ns=lambda: 1003_000_000))
    nav.lease.observe(decision(), 1001)
    nav.command_with_generation()
    snapshot = nav.sampled_decision
    msg = decision(seq=2, issued_ms=1002, expires_ms=1070)
    if event == "zero":
        msg.twist.linear.x = 0.
    if event == "replaced":
        msg.generation += 1
    if event == "withdraw":
        msg.active = False
    nav._closed = event == "closed"
    if event != "live":
        nav.lease.observe(msg, 1003)
    calls = []

    def send(*values):
        assert nav._lock.locked()
        calls.append(values)

    if event in ("live", "newer"):
        nav.commit_motion(snapshot, send)
        assert calls == [(1003_000_000, 1, 1080, SPEED) if event == "live" else (1003_000_000, 2, 1070, SPEED)]
    else:
        with pytest.raises(ValueError, match="REVOKED"):
            nav.commit_motion(snapshot, send)
        assert not calls
    assert snapshot["seq"] == 1 and snapshot["twist"] == snapshot["velocity"] == list(SPEED)
