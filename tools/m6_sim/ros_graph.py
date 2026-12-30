# SPDX-License-Identifier: Apache-2.0
"""Exercise M1/M3 and the M5 queue together on a private localhost-only ROS graph."""
from contextlib import ExitStack
from hashlib import sha256
import math
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros_pkgs/hn_device/test"))
from graph import Graph, Motion, Req, String, ms, rclpy, require_local_domain, trace_limits  # noqa: E402


def queue_at_start(stack, path):
    p = Patrol(path, CampusMap.synthetic(), mode="SIM")
    stack.callback(p.close)
    if p.state["run_id"] is None:
        approved = p.command("route", "save", name="M6 SIM", points=p.map.demo_points()[0])
        p.command("approve", "approve", **approved)
        for request in ("first", "next"):
            p.command(request, "enqueue", route_id=approved["route_id"])
        p.command("arm", "arm")
    return p


def observe(g, p):
    # Sim.tick supplies a fixed pose and independent velocity input. The test
    # uses its local origin, not these coordinates for a distance measurement.
    status = g.sim.diag
    return p.tick(Observation(0., 0., speed=g.sim.state.twist.linear.x,
                              stopped=status["stop_confirmed"] == "true",
                              safe=status["reason"] == "READY", soc=g.sim.state.battery_ratio,
                              fault="" if status["reason"] == "READY" else status["reason"]))


def check_quiet(g, command_count, tx_count, decision_count):
    assert g.stopped() and not g.motion.active and g.motion.mode == Motion.NONE
    assert not any(m.active for m in g.decisions[decision_count:])
    assert len(g.commands) == command_count
    assert not any(0x120 <= f.id <= 0x123 for f in g.tx[tx_count:])


def interrupt(g, p):
    goal = observe(g, p)
    assert goal and goal["name"] == "W1"
    g.auto()
    g.sensor["vx"] = .15
    g.wait(lambda: g.sim.diag.get("stop_confirmed") == "false" and g.sim.state.twist.linear.x > .1)
    assert observe(g, p)["id"] == goal["id"] and g.mcu.active
    old = (goal["id"], goal["run_id"], goal["attempt"])
    started = ms()
    g.inject.publish(String(data="estop"))
    g.wait(lambda: g.stopped() and not g.motion.active and g.sim.diag.get("estop_latched") == "true")
    withdrawn = ms() - started
    assert g.sim.diag["stop_confirmed"] == "false" and g.sim.diag["reason"] == "ESTOP"
    assert observe(g, p) is None and p.state["reason"] == "ESTOP"
    assert not p.arrive(*old)
    g.record("output revoked while synthetic odometry is still moving", elapsed_ms=withdrawn)
    checkpoint = len(g.commands), len(g.tx), len(g.decisions)
    assert checkpoint[0] and g.mcu.applied
    g.run_for(80)
    check_quiet(g, *checkpoint)
    g.inject.publish(String(data="clear"))
    g.run_for(100)
    g.request.publish(g.req(Req.ACQUIRE_AUTO, generation=2))
    g.run_for(100)
    assert g.sim.diag["stop_confirmed"] == "false"
    g.sensor.clear()
    g.wait(lambda: g.sim.diag.get("stop_confirmed") == "true")
    stopped = ms() - started
    assert g.sim.diag["estop_latched"] == "true" and observe(g, p) is None
    g.rebind()
    g.inject.publish(String(data="replay"))
    g.wait(lambda: g.mcu.reason == "SESSION")
    g.request.publish(g.req(Req.ACQUIRE_AUTO))
    g.inputs = {Req.APP: (), Req.PERMIT: (), Req.NAV: (.5,)}
    g.run_for(200)
    check_quiet(g, *checkpoint)
    assert g.mcu.applied == 0 and g.sim.diag["estop_latched"] == "true"
    assert not observe(g, p) and p.state["queue_state"] == "HELD"
    assert p.report(goal["run_id"])["missed"] == ["W1", "W2", "HOME"]
    g.record("release, rebind and replay cannot clear M1 latch")
    return old, dict(passed=True, run_id=g.run, queue_state=p.state["queue_state"],
                     observed_withdrawal_ms=withdrawn, synthetic_odom_confirmed_ms=stopped,
                     commands_after_release=len(g.commands) - checkpoint[0], log=g.logs)


def restart(g, p, prior_run, old):
    assert prior_run != g.run
    assert p.state["queue_state"] == "HELD" and p.state["reason"] == "RESTART"
    assert p.state["run_id"] == old[1] and not p.arrive(*old)
    assert len(p.snapshot()["queue"]) == 2
    # Keep timing current to isolate the old session ID from the input TTL.
    for kind, speed in ((Req.ACQUIRE_AUTO, 0.), (Req.APP, 0.), (Req.PERMIT, 0.), (Req.NAV, .5)):
        msg = g.req(kind, speed)
        msg.run_id = prior_run
        g.request.publish(msg)
    # A live stream without a fresh acquisition must not revive the old grant.
    g.inputs = {Req.APP: (), Req.PERMIT: (), Req.NAV: (.5,)}
    g.run_for(300)
    check_quiet(g, 0, 0, 0)
    assert g.mcu.applied == 0 and not observe(g, p) and p.state["queue_state"] == "HELD"
    assert g.motion.generation == 0
    g.record("new boot rejects old acquisition and late goal")
    return dict(passed=True, run_id=g.run, queue_state=p.state["queue_state"],
                approved_commands=len(g.commands), applied=g.mcu.applied, log=g.logs)


def replay_limits(path, audit):
    """Feed the very same raw proposals to M3. No decisions return to MuJoCo."""
    assert sha256(path.read_bytes()).hexdigest() == audit["replay_prefix_sha256"]
    with ExitStack() as stack:
        g = Graph(stack, path)
        trace_limits(g)
        first = audit["first_outside"]
        assert len(g.commands) == first["step"] and len(g.samples) == first["step"] + 1
        rejected = g.samples[-1].command.targets
        assert set(rejected.name) == set(first["target_rad"])
        assert all(math.isclose(value, first["target_rad"][name], rel_tol=1e-6, abs_tol=1e-8)
                   for name, value in zip(rejected.name, rejected.position, strict=True))
        checkpoint = len(g.commands), len(g.tx), len(g.decisions)
        g.run_for(160)
        check_quiet(g, *checkpoint)
        return dict(passed=True, reason="TARGET_LIMIT", approved=len(g.commands),
                    rejected_step=first["step"], constraints=first["constraints"], log=g.logs)


def run_scenarios(traces=None, stop=None):
    require_local_domain()
    if not __debug__ or os.getenv("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp":
        raise RuntimeError("M6 graph requires assertions and the isolated Fast DDS test configuration")
    with TemporaryDirectory() as directory:
        path = Path(directory) / "patrol.sqlite"
        rclpy.init(args=[])
        try:
            with ExitStack() as stack:
                g = Graph(stack, None)
                old, cut = interrupt(g, queue_at_start(stack, path))
            with ExitStack() as stack:
                reboot = restart(Graph(stack, None), queue_at_start(stack, path), cut["run_id"], old)
            results = dict(ros_estop=cut, ros_restart=reboot)
            if traces is not None:
                for name in ("stop_forward", "stop_turn"):
                    results["limit_" + name] = replay_limits(traces / f"{name}.txt", stop[name]["m3_target_check"])
        finally:
            rclpy.try_shutdown()
    return results
