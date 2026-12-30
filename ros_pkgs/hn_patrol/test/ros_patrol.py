#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Actual Nav2 + M1 + M5 on a synthetic map, with SimNav and planar kinematics.

Provide pinned route_walk and hn_robot_state on PYTHONPATH, plus the local
hn_patrol package. --nav2 takes the pinned hn_nav2_sim/config/nav2_params.yaml.
No hardware, vehicle bridge, gait policy or actuator model runs in this test.
"""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import secrets
import sys
from tempfile import TemporaryDirectory
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import TwistStamped
from hn_robot_state import StateEstimator
from hn_robot_state.ros_node import StatusPublisher
from hn_sim_interfaces.msg import Motion, Request
from nav2_msgs.action import Spin
from rclpy.action import ActionClient
from sim_ros import SimRos

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hn_motion_guard/test"))
from sim_support import SimDevices, require_local_domain
from nav2_sim import launch
from hn_patrol.guarded_sim_nav import GuardedSimNav
from hn_patrol.ros_nav import PatrolNav


class World:
    def __init__(self, stack, patrol, config, scratch):
        run_id = secrets.randbelow(2**31 - 1) + 1
        self.node = rclpy.create_node("hn_patrol")
        stack.callback(self.node.destroy_node)
        self.driver = PatrolNav(self.node, patrol, run_id)
        self.devices = SimDevices(self.node)
        self.devices.power.percentage = .105  # Require exactly one virtual pre-charge.
        self.recovery = ActionClient(self.node, Spin, "/spin")
        self.spin_commands = []
        self.node.create_subscription(TwistStamped, "/cmd_vel_recovery", self.spin_commands.append, 10)
        self.steps = 0
        self.x = self.y = self.yaw = 0.
        self.commands, self.measured = [], []
        self.clock = SimRos(on_request=lambda *a: (False, "disabled"), sim_time=lambda: self.steps / 50, service=None)
        stack.callback(self.clock.close)
        self.nav = GuardedSimNav(run_id=run_id, mount_pos=(.2, 0., .1), mount_rot=np.eye(3))
        stack.callback(self.nav.close)
        self.status, self.estimator = StatusPublisher(), StateEstimator()
        stack.callback(self.status.close)
        self.procs = launch(stack, config, scratch, run_id)
        self.solitary = False
        self.undock_ticks = 0
        self.fault = None

    def graph(self):
        def writers(topic):
            return [p.node_name for p in self.node.get_publishers_info_by_topic(topic)]
        assert writers("/cmd_vel") == ["hn_motion_guard"], writers("/cmd_vel")
        assert writers("/sim/m5/decision") == ["hn_motion_guard"]
        assert writers("/cmd_vel_nav") == ["controller_server"], writers("/cmd_vel_nav")
        assert set(writers("/cmd_vel_recovery")) == {"behavior_server"}, writers("/cmd_vel_recovery")
        self.solitary = True

    def step(self, drive=True):
        end = time.monotonic() + .02
        for name, proc in self.procs.items():
            assert proc.poll() is None, (name, proc.returncode)
        if self.solitary:
            self.graph()
        k = self.steps
        self.steps += 1
        t = self.steps / 50
        self.clock.publish_clock(t)
        vx, vy, wz = map(float, self.nav.command())
        self.commands.append([k / 50, vx, vy, wz])
        self.x += (vx * math.cos(self.yaw) - vy * math.sin(self.yaw)) / 50
        self.y += (vx * math.sin(self.yaw) + vy * math.cos(self.yaw)) / 50
        self.yaw += wz / 50
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        vel = (vx, vy, 0.)
        self.nav.publish_state(t, (self.x, self.y, .30), ((c, -s, 0.), (s, c, 0.), (0., 0., 1.)), vel, (0., 0., wz))
        cfg = self.estimator.cfg
        # Inject measured posture into the real state estimator. These are sensor
        # fixtures, not simulated limb motion or a physical fall.
        roll = math.pi / 4 if self.fault == "tilt" else 0.
        report = self.estimator.update({"projected_gravity_b": (0., -math.sin(roll), -math.cos(roll)),
                                        "base_lin_vel_b": vel, "command": (vx, vy, wz),
                                        "base_pos_z": .08 if self.fault == "collapse" else .30,
                                        "height_hits_z": np.zeros(cfg.scan_nx * cfg.scan_ny)}, t)
        if self.fault != "stale":
            self.status.publish(report)
        phase = self.driver.patrol.state["phase"]
        charging = phase == "CHARGING"
        # Wait for the final battery measurement to pass through M1 before reporting separation.
        self.undock_ticks = self.undock_ticks + 1 if phase == "UNDOCK" else 0
        docked = charging or phase == "DOCK" or 0 < self.undock_ticks < 10
        if phase in ("BRAKE", "DOCK", "CHARGING", "UNDOCK"):
            assert not any((vx, vy, wz)), "motion during charge"
        # The virtual battery goes through the normal M1 battery validity checks.
        power = self.devices.power
        if charging:
            power.percentage = min(1., power.percentage + .01)
        else:
            power.percentage = max(0., power.percentage - self.driver.patrol.energy.cost(math.hypot(vx, vy)/50))
        if k % 3 == 0:
            self.nav.publish_scan(t, np.array([[3., 0., -.4]]), [False])
            self.devices.publish(Time(sec=self.steps // 50, nanosec=self.steps % 50 * 20_000_000))
        if drive:
            self.driver.step(applied=(vx, vy, wz), docked=docked, charging=charging)
        while (remaining := end - time.monotonic()) > 0:
            rclpy.spin_once(self.node, timeout_sec=remaining)
        d = self.driver
        self.measured.append([t, self.x, self.y, self.yaw, d.motion.reason, d.diag.get("reason", ""),
                              d.motion.generation, d.motion.mode, d.diag.get("stop_confirmed") == "true"])

    def wait(self, condition, seconds=5., drive=True):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > deadline:
                raise AssertionError((self.measured[-1:], self.driver.diag, self.driver.events[-5:]))
            self.step(drive)

    def ready(self):
        d = self.driver
        self.wait(lambda: d.follow.server_is_ready() and self.recovery.server_is_ready()
                  and d.observation() and d.observation().stopped and self.node.count_publishers("/cmd_vel_nav")
                  and self.node.count_publishers("/cmd_vel_recovery"), 20, drive=False)
        # Lifecycle action servers can be discoverable during configuration.
        for _ in range(50):
            self.step(False)
        self.graph()
        assert not any(any(row[1:]) for row in self.commands)
        spin = self.recovery.send_goal_async(Spin.Goal(target_yaw=.4, time_allowance=Duration(sec=5)))
        self.wait(spin.done, drive=False)
        handle = spin.result()
        assert handle.accepted
        self.wait(lambda: any(m.twist.angular.z for m in self.spin_commands), drive=False)
        result = handle.get_result_async()
        handle.cancel_goal_async()
        self.wait(result.done, drive=False)
        assert not any(any(row[1:]) for row in self.commands), "recovery bypassed the guard"
        print("PASS isolated recovery command and sole /cmd_vel writer", flush=True)


def run(world, patrol, fault_only):
    d = world.driver
    route = patrol.command("save", "save", name="SIM W1 W2",
                           points=[dict(name=f"W{i}", x=.75*i, y=0., inspect=True) for i in (1, 2)])
    patrol.command("approve", "approve", **route)
    patrol.command("enqueue", "enqueue", route_id=route["route_id"])
    patrol.command("arm", "arm")
    if fault_only == "guard_exit":
        return receiver_expiry(world)
    if fault_only:
        return {"failure": interrupt(world, patrol, fault_only), "events": d.events}
    inspected, interrupted = [], False
    for _ in range(1800):
        world.step()
        snapshot = patrol.snapshot()
        if snapshot["phase"] == "INSPECT":
            assert d.observation().stopped
            inspected.append(snapshot["goal"]["name"])
            goal = snapshot["goal"]
            assert patrol.inspect("NORMAL", evidence=f"SIM-{world.steps}", captured_at=patrol.clock(), goal_id=goal["id"],
                                  run_id=goal["run_id"], attempt=goal["attempt"])
            world.devices.power.percentage -= patrol.energy.per_inspection
        elif d.goal and d.goal["name"] == "W2" and not interrupted and world.x > .95:
            interrupted = True
            d.revoke()
            patrol.command("pause", "pause")
            world.wait(lambda: not d.canceling and d.observation().stopped and d.motion.mode == Motion.NONE)
            assert any(x["event"] == "canceled" for x in d.events)
            d.acquire(Motion.TELEOP)
            for pressed, count in ((True, 7), (False, 3), (True, 12)):
                for _ in range(count):
                    d.request(Request.APP)
                    d.request(Request.TELEOP, pressed=pressed, vx=-.20)
                    world.step()
                if count == 7:
                    assert not d.motion.active and d.motion.reason == "WAIT_RELEASE"
            assert d.motion.active and d.motion.mode == Motion.TELEOP and world.nav.command()[0] < 0
            d.request(Request.TELEOP, pressed=False)
            world.wait(lambda: d.motion.reason == "DEADMAN_RELEASED" and d.observation().stopped)
            world.step()  # Persist the same qualified stop before requesting a rejoin.
            assert patrol.snapshot()["queue_state"] == "HELD"
            patrol.command("resume", "resume")
            print("PASS FollowPath cancellation, manual release/press, stop and resume", flush=True)
        elif inspected == ["W1", "W2"] and snapshot["phase"] == "IDLE" and d.observation().stopped:
            break
    else:
        raise AssertionError((snapshot, d.events, world.measured[-1:]))
    assert interrupted and math.hypot(world.x, world.y) < .2 and inspected == ["W1", "W2"]
    success = [e["name"] for e in d.events if e["event"] == "succeeded"]
    assert success == ["W1", "W2", "HOME"], d.events
    completed = patrol.report(snapshot["runs"][0]["id"])
    charges = completed["charges"]
    assert len(charges) == 1 and charges[0]["kind"] == "PRE" and charges[0]["separated_at"]
    assert completed["run"]["status"] == "SUCCEEDED" and not completed["missed"]
    assert .10 <= completed["run"]["final_soc"] < charges[0]["final_soc"]
    print("PASS simulated BMS, pre-charge, separation and reserve", flush=True)
    report = dict(patrol=completed, commands=world.commands.copy(), measured=world.measured.copy(), inspected=inspected,
                  goals=success, recovery_messages=len(world.spin_commands), sole_writer="hn_motion_guard",
                  events=d.events.copy(), plant="SimNav planar kinematics", map="synthetic")
    print("PASS W1, W2 and return with Nav2", flush=True)

    patrol.command("enqueue-second", "enqueue", route_id=route["route_id"])
    if patrol.snapshot()["queue_state"] != "ARMED":
        patrol.command("arm-second", "arm")
    report["failure"] = interrupt(world, patrol, "stale")
    return report


def receiver_expiry(world):
    """Remove only this world's guard. Sample the real consumer without /clock ticks."""
    nav = world.nav
    samples = []

    def moving():
        command, now, issued, expires = nav.command_sample()
        if not world.driver.motion.active or command[0] <= .15:
            return False
        samples.append((now, issued, expires, float(command[0])))
        return True

    world.wait(moving, 12)
    guard = world.procs["guard_nav"]
    guard.kill()  # No shutdown callback or final zero can mask a receiver failure.
    end = time.monotonic() + .55
    while time.monotonic() < end:
        command, now, issued, expires = nav.command_sample()
        samples.append((now, issued, expires, float(command[0])))
        assert 0 < expires - issued <= 80
        if now >= expires:
            assert not any(command), "expired velocity reached SimNav"
        time.sleep(.002)
    guard.wait(timeout=2)
    assert samples[-1][0] > samples[-1][2]
    assert not any(nav.command())
    last = max(t - start for t, start, _, vx in samples if vx)
    print(f"PASS guard exit, last nonzero at {last:.2f} ms from issue, none after expiry", flush=True)
    return dict(fault="guard_exit", last_nonzero_age_ms=last, expired_nonzero=0,
                columns=["read_ms", "issued_ms", "expires_ms", "vx"], samples=samples)


def interrupt(world, patrol, fault):
    d = world.driver
    start, first_event = world.steps, len(d.events)
    world.wait(lambda: d.motion.active and abs(world.nav.command()[0]) > .10, 12)
    world.fault = fault
    injected = world.steps
    reason = "LOCOMOTION_STALE" if fault == "stale" else "LOCOMOTION_UNSAFE"
    world.wait(lambda: not d.motion.active and d.diag.get("reason") == reason and not any(world.nav.command()))
    zero = world.steps
    code = int(d.diag["locomotion_code"])
    if fault != "stale":
        assert code == {"tilt": 3, "collapse": 5}[fault], code
    world.wait(lambda: not d.goal and any(e["event"] == "canceled" for e in d.events[first_event:]))
    canceled = world.steps
    world.fault = None
    world.wait(lambda: d.diag.get("reason") == "HELD" and d.diag["stop_confirmed"] == "true")
    stopped = world.steps
    for _ in range(15):
        world.step()
    assert not any(any(row[1:]) for row in world.commands[zero:])
    assert patrol.snapshot()["queue_state"] == "HELD"
    print(f"PASS {fault}, {reason}, stop and no restart", flush=True)
    interrupted = patrol.report(patrol.state["run_id"])
    assert interrupted["missed"] == ["W1", "W2", "HOME"]
    return dict(patrol=interrupted, fault=fault, reason=reason, code=code, measured=world.measured[start:],
                commands=world.commands[start:], queue_state="HELD", events=d.events[first_event:],
                injected_s=injected / 50, zero_s=zero / 50, canceled_s=canceled / 50,
                recovered_and_stopped_s=stopped / 50)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nav2", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--fault-only", choices=("stale", "tilt", "collapse", "guard_exit"),
                        help="Run a single failure in a fresh graph. Default runs a patrol then stale feedback.")
    args = parser.parse_args()
    if not __debug__ or args.output.exists():
        parser.error("enable Python assertions and provide a new output path")
    require_local_domain()
    from hn_patrol.engine import Patrol
    from hn_patrol.route import CampusMap
    with ExitStack() as stack:
        scratch = Path(stack.enter_context(TemporaryDirectory()))
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        patrol = Patrol(scratch / "patrol.db", CampusMap.synthetic(), mode="SIM")
        stack.callback(patrol.close)
        world = World(stack, patrol, args.nav2, scratch)
        world.ready()
        output = run(world, patrol, args.fault_only)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(output, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
