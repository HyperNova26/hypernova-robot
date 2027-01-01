# SPDX-License-Identifier: Apache-2.0
"""Host control invariants, using only HYPER packages and in-memory ports."""
import ast
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from hn_patrol.control import motion_budget
from hn_policy.session import KD, KP, NOMINAL, SLOTS
from hn_runtime.feedback import DeviceFeedback
from hn_runtime.motion import MotionOwner
from hn_runtime.observation import ObservationSource, SensorSample
from hn_runtime.supervisor import ControlWindow, FinalVeto, Supervisor


ROOT = Path(__file__).resolve().parents[2]
MS = 1_000_000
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
assert not set(sys.modules).intersection(('rclpy', 'mujoco', 'hn_gateway', 'm18_joint_ranges'))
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


def tick(host, seq, commit=None, dispatch=None, quiet=401):
    now = 1000 + 20 * (seq - 1)
    moving = commit is not None
    command = MOVE if moving else ZERO
    sample = dict(run_id=7, generation=1, seq=seq, mode=1, retired=False,
                  issued_ms=now-4, expires_ms=now+70, received_ms=now-2,
                  twist=list(command), velocity=list(command))
    window = ControlWindow(start_ns=now*MS, run_id=7, generation=1, intent_generation=1,
                           connected=True, canceling=False, deadline_ms=now+250, manual=0,
                           manual_until_ms=0, limit_ms=now+70, source_ms=(now-5,)*3,
                           lease=(now, now-4, now+70), authorized=command)
    feedback = DeviceFeedback(now-20, now-18, seq-1, NOMINAL, (0.,)*12, (0.,)*12, None, None)
    host.cycle(window, feedback if seq > 1 else None, seq=seq, receiver=sample if seq > 1 else None,
               command=command, scale=1., stopped=not moving, quiet=quiet, inhibited=False,
               finished=lambda: (now+1)*MS, commit=commit, dispatch=dispatch or (lambda *args: None))


@pytest.fixture
def host():
    control = Supervisor(ObservationSource(Sensors(), start_us=1_000_000), lambda mode: Actor())
    for seq in range(1, 4):
        tick(control, seq)
    assert control.control.session.bound and not control.actor.calls
    return control


def send_once(sample, send):
    send(1063*MS, sample["seq"], sample["expires_ms"], MOVE)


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
    assert calls == ([] if when == "before" else [40])
    assert not host.control.session.bound and not host.source.stamps


def test_short_dwell_cannot_install_an_actor():
    host = Supervisor(ObservationSource(Sensors(), start_us=1_000_000), lambda mode: pytest.fail("installed"))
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
