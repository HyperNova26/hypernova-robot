# SPDX-License-Identifier: Apache-2.0
"""Shared 50 Hz SIM graph. M10 replaces planar integration with a MuJoCo plant."""
from collections import deque
import math
from pathlib import Path
import secrets
import sys
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import TwistStamped
from hn_robot_state import StateEstimator
from hn_robot_state.ros_node import StatusPublisher
from nav2_msgs.action import Spin
from rclpy.action import ActionClient
from sim_ros import SimRos

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hn_motion_guard/test"))
from sim_support import SimDevices, require_local_domain
from nav2_sim import launch
from hn_patrol.guarded_sim_nav import GuardedSimNav
from hn_patrol.ros_nav import PatrolNav, identity, ms
from hn_patrol.energy import RESERVE


class World:
    def __init__(self, stack, patrol, config, scratch, *, live=False, campus_inputs=None, gait=None):
        require_local_domain()
        if gait is not None and not campus_inputs:
            raise ValueError("MuJoCo requires campus SIM inputs")
        self.gait = gait
        self.policy_input = (0., 0., 0.)
        self.last_lease = (0., 0, 0)
        if campus_inputs is None:
            if patrol.mode != "SIM" or not patrol.map._synthetic:
                raise ValueError("the standalone rig requires a synthetic SIM road")
        elif not live or patrol is not None:
            raise ValueError("campus SIM requires a fresh live graph before creating Patrol")
        self.live = live
        run_id = secrets.randbelow(2**31 - 1) + 1
        self.node = rclpy.create_node("hn_patrol")
        stack.callback(self.node.destroy_node)
        self.driver = None
        self.campus_monitor = None
        if campus_inputs:
            from campus_runtime import CampusMonitor
            self.campus_monitor = CampusMonitor(self, campus_inputs)
        self.devices = SimDevices(self.node)
        self.devices.power.percentage = .105  # Require exactly one virtual pre-charge.
        self.spin_commands = []
        if not live:
            self.recovery = ActionClient(self.node, Spin, "/spin")
            self.node.create_subscription(TwistStamped, "/cmd_vel_recovery", self.spin_commands.append, 10)
        self.steps = 0
        self.x, self.y = (campus_inputs.campus if campus_inputs else patrol.map).station
        self.yaw = 0.
        self.commands, self.measured = (deque(maxlen=500), deque(maxlen=500)) if live else ([], [])
        self.clock = SimRos(on_request=lambda *a: (False, "disabled"), sim_time=lambda: self.steps / 50, service=None)
        stack.callback(self.clock.close)
        self.nav = GuardedSimNav(run_id=run_id, mount_pos=gait.lidar.mount_pos if gait else (.2, 0., .1),
                                 mount_rot=gait.lidar.mount_rot if gait else np.eye(3))
        stack.callback(self.nav.close)
        self.status = StatusPublisher()
        self.estimator = StateEstimator(scan_shape=gait.io.hs_shape if gait else None)
        stack.callback(self.status.close)
        self.procs = launch(stack, config, scratch, run_id, managed_shutdown=live,
                            campus_dir=campus_inputs.directory if campus_inputs else None, gait=gait is not None)
        self.solitary = False
        self.undock_ticks = 0
        self.docked = self.charging = False
        self.blocked_reason = ""
        self.fault = None
        if campus_inputs:
            from hn_patrol.engine import Patrol
            deadline = time.monotonic() + 35.
            while not self.campus_monitor.status()["ready"]:
                if self.campus_monitor.guard.latched or time.monotonic() > deadline:
                    raise RuntimeError(f"Campus SIM startup blocked: {self.campus_monitor.status()}")
                self.step(False, connected=False)
            patrol = Patrol(":memory:", campus_inputs.campus, mode="SIM", web_nav2=True,
                            nav2_costmap=self.campus_monitor.guard.grid)
            stack.callback(patrol.close)
            patrol.campus_status = self.campus_monitor.status
            if gait:
                patrol.control_version = "M10-MuJoCo-Campus-v3"
        self.driver = PatrolNav(self.node, patrol, run_id, live=live,
                                joint_stop=(lambda: gait.still) if gait else None)

    def graph(self):
        def writers(topic):
            return [p.node_name for p in self.node.get_publishers_info_by_topic(topic)]
        for topic, source in (("/cmd_vel", "hn_motion_guard"), ("/sim/m5/decision", "hn_motion_guard"),
                              ("/cmd_vel_nav", "controller_server")):
            if writers(topic) != [source]:
                raise RuntimeError(f"unexpected SIM writer on {topic}")
        if set(writers("/cmd_vel_recovery")) != {"behavior_server"}:
            raise RuntimeError("unexpected recovery writer")
        self.solitary = True

    def _move(self, phase, connected):
        """Only the guarded receiver can supply velocity. The model can veto it."""
        sample, now, issued, expires = self.nav.command_sample()
        self.last_lease = (now, issued, expires)
        vx, vy, wz = map(float, sample)
        if not any((vx, vy, wz)):
            return vx, vy, wz
        p = self.driver.patrol
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x = self.x + (vx * c - vy * s) / 50
        y = self.y + (vx * s + vy * c) / 50
        cost = p.energy.cost(math.hypot(vx, vy) / 50)
        if phase in ("DOCK", "CHARGING", "UNDOCK") or self.docked:
            self.driver.revoke()
            raise RuntimeError("nonzero guard input during charge")
        # A web request may replace the intent between ticks, before DDS has
        # delivered STOP to the receiver. The live rig accepts AUTO only.
        intent = p.state["goal"]
        if self.live and (not connected or phase != "NAV" or p.state["queue_state"] != "ARMED"
                          or p.storage_fault or not intent or self.driver.canceling or not self.driver.goal
                          or identity(intent) != identity(self.driver.goal)):
            self.driver.revoke()
            return 0., 0., 0.
        if phase == "BRAKE":
            raise RuntimeError("nonzero guard input during charge braking")
        if self.campus_monitor and not self.campus_monitor.guard.clear(x, y):
            self.blocked_reason = "NAV2_POSITION_BLOCKED"
        elif self.live and (not p.map.free(x, y) or not p.map._clear((self.x, self.y), (x, y))):
            self.blocked_reason = "UNSAFE_POSITION"
        elif self.live and self.devices.power.percentage - cost < RESERVE:
            self.blocked_reason = "BATTERY_RESERVE"
        else:
            self.blocked_reason = ""
            if self.gait is None:
                self.x, self.y = x, y
                self.yaw += wz / 50
                self.devices.power.percentage = max(0., self.devices.power.percentage - cost)
            return vx, vy, wz
        goal = self.driver.goal
        self.driver.revoke()
        if goal:
            p.arrive(*identity(goal), success=False, failure_reason=self.blocked_reason)
        return 0., 0., 0.

    def _charger(self, phase, connected):
        # Current stops before contact opens. The final battery measurement
        # must pass through M1 before the SIM reports separation, even on cancel.
        self.charging = False
        if phase in ("DOCK", "CHARGING") and connected:
            obs = self.driver.observation()
            at_station = math.dist((self.x, self.y), self.driver.patrol.map.station) <= .2
            if obs and obs.stopped and at_station:
                self.undock_ticks = 0
                if phase == "DOCK":
                    self.docked = True
                elif self.docked:
                    self.charging = True
                    power = self.devices.power
                    power.percentage = min(1., power.percentage + .01)
                return
        if self.docked:
            self.undock_ticks += 1
            if self.undock_ticks >= 10:
                self.docked = False

    def _physics(self, t, command):
        g = self.gait
        before = self.x, self.y
        state = g.step(command)
        self.x, self.y, self.yaw = float(g.pos[0]), float(g.pos[1]), g.yaw
        after = self.x, self.y
        # Never overwrite measured motion with a prediction, even after STOP.
        guard = self.campus_monitor.guard
        if (not guard.campus.free(*after) or not guard.campus._clear(before, after)
                or (guard.reason == "READY" and not guard.clear(*after))):
            g.fault = g.fault or "UNSAFE_POSITION"
        if self.driver:
            power = self.devices.power
            power.percentage = max(0., power.percentage - self.driver.patrol.energy.cost(math.dist(before, after)))
            if power.percentage < RESERVE:
                g.fault = g.fault or "BATTERY_RESERVE"
        self.nav.publish_state(t, g.pos, g.rotation, state["base_lin_vel_b"], state["base_ang_vel_b"])
        self.status.publish(self.estimator.update(state, t))
        # The 20 Hz scan alternates 3 and 2 ticks on the 50 Hz policy clock.
        if self.steps * 2 // 5 != (self.steps - 1) * 2 // 5:
            self.nav.publish_scan(t, *g.scan())
        return g.fault

    def step(self, drive=True, *, connected=True, app_deadline_ms=None):
        end = time.monotonic() + .02
        for name, proc in self.procs.items():
            if proc.poll() is not None:
                raise RuntimeError(f"{name} exited with {proc.returncode}")
        if self.solitary:
            self.graph()
        k = self.steps
        self.steps += 1
        t = self.steps / 50
        self.clock.publish_clock(t)
        if self.live:
            now = ms()
            connected = connected and type(app_deadline_ms) is int and now < app_deadline_ms <= now + 1500
        phase = self.driver.patrol.state["phase"] if self.driver else "IDLE"
        fault = ""
        if self.campus_monitor:
            status = self.campus_monitor.status()
            if not status["ready"]:
                fault = self.blocked_reason = status["reason"]
            elif self.blocked_reason.startswith("NAV2_"):
                self.blocked_reason = ""
        if self.gait and self.gait.fault:
            fault = self.gait.fault
        if self.driver is None:
            if any(self.nav.command()):
                raise RuntimeError("unexpected motion before admission")
            vx, vy, wz = 0., 0., 0.
        else:
            vx, vy, wz = (0., 0., 0.) if fault else self._move(phase, connected)
        if self.gait:
            self.policy_input = vx, vy, wz
            physical_fault = self._physics(t, self.policy_input)
            # A rejected proposal uses stand. A fault discovered only after
            # integration must not erase the input that led to the measured pose.
            vx, vy, wz = map(float, self.gait.readback["command"])
            if physical_fault:
                fault = self.blocked_reason = physical_fault
        else:
            self._planar_state(t, vx, vy, wz)
        self.commands.append([k / 50, vx, vy, wz])
        self._charger(phase, connected and not fault)
        if k % 3 == 0:
            if not self.gait:
                self.nav.publish_scan(t, np.array([[3., 0., -.4]]), [False])
            self.devices.publish(Time(sec=self.steps // 50, nanosec=self.steps % 50 * 20_000_000))
        if drive:
            self.driver.step(connected=connected, applied=(vx, vy, wz),
                             docked=self.docked, charging=self.charging, app_deadline_ms=app_deadline_ms,
                             nav_fault=fault)
        while (remaining := end - time.monotonic()) > 0:
            rclpy.spin_once(self.node, timeout_sec=remaining)
        d = self.driver
        if d is None:
            return
        self.measured.append([t, self.x, self.y, self.yaw, d.motion.reason, d.diag.get("reason", ""),
                              d.motion.generation, d.motion.mode, d.diag.get("stop_confirmed") == "true"])

    def _planar_state(self, t, vx, vy, wz):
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

    def wait(self, condition, seconds=5., drive=True):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > deadline:
                raise TimeoutError((list(self.measured)[-1:], self.driver.diag, list(self.driver.events)[-5:]))
            self.step(drive)

    def ready(self):
        d = self.driver
        self.wait(lambda: d.follow.server_is_ready() and (self.live or self.recovery.server_is_ready())
                  and d.observation() and d.observation().stopped and self.node.count_publishers("/cmd_vel_nav")
                  and self.node.count_publishers("/cmd_vel_recovery"), 20, drive=False)
        # Lifecycle action servers can be discoverable during configuration.
        for _ in range(50):
            self.step(False)
        self.graph()
        if self.campus_monitor and not self.campus_monitor.status()["ready"]:
            raise RuntimeError(f"Campus SIM not ready: {self.campus_monitor.status()}")
        if any(any(row[1:]) for row in self.commands):
            raise RuntimeError("unexpected motion during startup")
        if self.live:
            return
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
