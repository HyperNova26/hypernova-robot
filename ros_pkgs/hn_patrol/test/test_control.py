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
        STOP = 4

        def __init__(self, **kwargs):
            super().__init__(twist=Fields(linear=Fields(), angular=Fields()), **kwargs)

    for path, members in {
        "action_msgs.msg": ["GoalStatus"], "diagnostic_msgs.msg": ["DiagnosticArray"],
        "geometry_msgs.msg": ["PoseStamped"], "hn_interfaces.msg": ["RobotState", "RunTarget", "Validity"],
        "nav2_msgs.action": ["FollowPath"], "nav_msgs.msg": ["Path"], "rclpy.action": ["ActionClient"],
        "sim_nav": ["SimNav"],
    }.items():
        monkeypatch.setitem(sys.modules, path, Fields(**dict.fromkeys(members, object)))
    monkeypatch.setitem(sys.modules, "hn_sim_interfaces.msg", Fields(GuardAssessment=object, Motion=object, Request=Request))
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
    nav._guard_gid, nav._decision_ns = None, 0
    writer = Fields(node_name="hn_motion_guard", node_namespace="/", endpoint_gid=[1])
    nav._node = Fields(get_publishers_info_by_topic=lambda _: [writer])
    nav._cmd, nav._cmd_wall = np.array(SPEED), 1.001
    nav.lease = VelocityLease(41)
    now = 1002
    monkeypatch.setitem(receiver.command_with_generation.__globals__, "time",
                        Fields(monotonic_ns=lambda: now * 1_000_000))
    calls = []
    forward = control.forward
    monkeypatch.setattr(control, "forward", lambda v: calls.append(v) or forward(v))
    assert not nav.command().any()  # Twist alone
    nav._on_motion(decision(mode=mode))
    assert nav.sampled_decision_ns == 0
    now += 1
    nav._on_motion(decision(mode=mode))  # An ignored duplicate cannot refresh receipt.
    nav._cmd[0] = float(np.float32(.45))  # Equal after rounding alone is insufficient.
    assert not nav.command().any() and not calls
    nav._cmd[0] = .45
    velocity, stamp, issued, expiry, generation = nav.command_with_generation()
    assert calls == [.45] and (stamp, issued, expiry, generation) == (1003, 1000, 1080, 1)
    assert nav.sampled_decision_ns == 1002_000_000
    assert nav.sampled_decision["received_ms"] == pytest.approx(1001)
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
    nav._decision_ns = 0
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


def test_diagnostic_text_cannot_grant_renew_or_revoke_motion(adapters, monkeypatch):
    from hn_patrol.assessment import Assessment
    driver, _ = adapters
    d = object.__new__(driver)
    g = driver.observation.__globals__
    monkeypatch.setitem(g, "ms", lambda: 1100)
    monkeypatch.setitem(g, "RunTarget", Fields(SIM=1))
    monkeypatch.setitem(g, "Validity", Fields(VALID=1))
    monkeypatch.setitem(g, "Motion", Fields(AUTO=1, TELEOP=2))
    v = Fields(value=1)
    pos = Fields(x=0., y=0.)
    twist = Fields(linear=pos, angular=Fields(z=0.))
    d.robot = Fields(run_target=v, header=Fields(frame_id="pair360_map"), pose_validity=v,
                     twist_validity=v, battery_validity=v, ready_to_walk=True, battery_ratio=.7,
                     pose=Fields(position=pos, orientation=Fields(x=0., y=0., z=0., w=1.)), twist=twist)
    d.motion = Fields(issued_ms=1050, twist=twist, mode=0)
    d.joint_stop, d.station_available, d.observed, d.assessment = None, True, 1080, Assessment()
    d._health(Fields(status=[Fields(values=[Fields(key=k, value=v) for k, v in
                            dict(reason="READY", stop_confirmed="true", assessed_steady_ms="1100").items()])]))
    assert not d.observation().safe and not d.observation().stopped
    d._assessment(Fields(version=1, sim_time_ns=20_000_000, assessed_steady_ms=1000,
                         auto_eligible=True, teleop_eligible=True, held=False, estop_latched=False,
                         reason="표시용", stop_confirmed=True))
    d._health(Fields(status=[]))
    assert d.source_times() == (1080, 1000, 1050) and d.observation().stopped
    monkeypatch.setitem(g, "ms", lambda: 1120)
    assert not d.observation().safe


@pytest.mark.parametrize("code", [105, 106, 0, None, True, -1, 65536])
def test_follow_path_failure_is_preserved_in_run_report(adapters, code):
    from contextlib import closing
    from hn_patrol.engine import Observation, Patrol
    from hn_patrol.route import CampusMap

    driver, _ = adapters
    with closing(Patrol(":memory:", CampusMap.synthetic(), mode="SIM", web_nav2=True)) as p:
        p.tick(Observation(0., 0.))
        saved = p.command("save", "save", name="test", points=[
            dict(name="W1", x=.6, y=0., required=True, inspect=True)])
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        d = object.__new__(driver)
        d.goal, d.patrol = p.tick(Observation(0., 0.)), p
        run = d.goal["run_id"]
        d.started, d.gen, d.actions, d.canceled, d.live, d.events = 1, 2, 1, 0, True, []
        d.robot = Fields(header=Fields(stamp=Fields(sec=1, nanosec=0)))
        d.result, d.request = Fields(done=lambda: True), lambda kind: None
        d._finish(False, "aborted", error_code=code)
        entry, = [e["detail"] for e in p.report(run)["events"] if e["kind"] == "NAV2"]
        assert entry["identity"][1] == run and entry["event"] == "aborted"
        assert entry.get("follow_path_error") == (code if code in (105, 106) else None)
