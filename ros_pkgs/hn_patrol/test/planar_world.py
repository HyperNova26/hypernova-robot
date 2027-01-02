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
from sim_nav import ODOM_FRAME, TFMessage, _tf
from sim_ros import SimRos

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hn_motion_guard/test"))
from sim_support import SimDevices, require_local_domain
from nav2_sim import launch
from hn_patrol.guarded_sim_nav import GuardedSimNav
from hn_patrol.control import stationary_and_released
from hn_patrol.sim_shutdown import veto_shutdown
from hn_patrol.sim_receive import Inbox
from hn_patrol.ros_nav import PatrolNav, identity, ms
from hn_patrol.energy import Energy, RESERVE
from hn_patrol.engine import Patrol


class World:
    def __init__(self, stack, patrol, config, scratch, *, live=False, campus_inputs=None, gait=None, crossing=None,
                 forecast=None, tracking="reference", freshness=None, sensors=None, patrol_factory=Patrol, persist=False,
                 turn_first=False):
        require_local_domain()
        if sensors and (not live or not campus_inputs or gait or crossing):
            raise ValueError("sensor trials require the isolated planar campus SIM")
        self.sensors = sensors
        self.inbox = Inbox() if getattr(sensors, "separate_receive", False) else None
        self.cadence = None
        self.timing = None
        self.drive = getattr(sensors, "drive", None)
        self.candidate = None
        if gait is not None and not campus_inputs:
            raise ValueError("MuJoCo requires campus SIM inputs")
        self.gait = gait
        self.tracking = tracking
        # A path forecast can account for gait sway. The simulated pack always
        # charges the same amount per metre of measured motion.
        self.meter = Energy()
        if crossing and not gait:
            raise ValueError("a crossing requires the 3D gait rig")
        self.crossing = crossing
        self.crossing_pending = False
        self.authorized = (0., 0., 0.)
        self.lease_generation = 0
        self.lease_trial = None
        self.speed_scale = 1.
        self.grid_expired_during_step = False
        self.policy_input = (0., 0., 0.)
        self.turn = None
        self.top_up = None
        if self.drive and self.inbox is None:
            # Keep the three state streams serviced even when physics uses
            # a full tick. This only polls pending callbacks, never extends a lease.
            from state_service import top_up
            self.top_up = top_up
        self.freshness = freshness
        self.last_lease = (0., 0, 0)
        if campus_inputs is None:
            if patrol.mode != "SIM" or not patrol.map._synthetic:
                raise ValueError("the standalone rig requires a synthetic SIM road")
        elif not live or patrol is not None:
            raise ValueError("campus SIM requires a fresh live graph before creating Patrol")
        self.live = live
        self.manual = None
        run_id = secrets.randbelow(2**31 - 1) + 1
        self.node = rclpy.create_node("hn_patrol")
        if self.drive:
            def candidate(msg):
                value = [msg.twist.linear.x, msg.twist.angular.z]
                if self.inbox is None:
                    self.candidate = value
                else:
                    self.inbox.put(setattr, self, "candidate", value)
            self.node.create_subscription(TwistStamped, "/cmd_vel_nav", candidate, 1)
        stack.callback(self.node.destroy_node)
        if turn_first:
            if not self.drive or getattr(sensors, "scenario", None) != "route12":
                raise ValueError("turn-first tracking requires the route12 rig")
            from m36_route_odom import install
            install(self.node)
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
        if sensors:
            self.x, self.y, self.yaw = sensors.estimator.localizer.pose.tolist()
        self.commands, self.measured = (deque(maxlen=500), deque(maxlen=500)) if live else ([], [])
        self.clock = SimRos(on_request=lambda *a: (False, "disabled"), sim_time=lambda: self.steps / 50, service=None)
        stack.callback(self.clock.close)
        receiver = dict(run_id=run_id, mount_pos=gait.lidar.mount_pos if gait else (.2, 0., .1),
                        mount_rot=gait.lidar.mount_rot if gait else np.eye(3))
        if gait and gait.trial and gait.trial.config.delay_ms:
            from delay_trial import delayed_receiver
            self.nav = delayed_receiver(GuardedSimNav, gait.trial.config.delay_ms, **receiver)
        else:
            self.nav = GuardedSimNav(**receiver)
        stack.callback(self.nav.close)
        if self.inbox is not None:
            self.nav.inbox = self.inbox
        self.status = StatusPublisher()
        model = gait or (self.drive and self.drive.world)
        self.estimator = StateEstimator(scan_shape=model.io.hs_shape if model else None)
        stack.callback(self.status.close)
        self.procs = launch(stack, config, scratch, run_id, managed_shutdown=live,
                            campus_dir=campus_inputs.directory if campus_inputs else None, gait=gait is not None,
                            crossing=crossing is not None or sensors is not None, tracking=tracking,
                            reversible=self.drive is not None and not turn_first, turn_first=turn_first,
                            recovery_fd=getattr(sensors, "recovery_fd", None))
        self.solitary = False
        self.undock_ticks = 0
        self.docked = self.charging = False
        self.charge_stalled = False
        self.blocked_reason = ""
        self.fault = None
        if campus_inputs:
            deadline = time.monotonic() + 35.
            while not self.campus_monitor.status()["ready"]:
                if self.campus_monitor.guard.latched or time.monotonic() > deadline:
                    raise RuntimeError(f"Campus SIM startup blocked: {self.campus_monitor.status()}")
                self.step(False, connected=False)
            # Never share a test database with another run or a deployed service.
            database = scratch/"patrol.db" if persist else ":memory:"
            if persist:
                database.touch(exist_ok=False)
            patrol = patrol_factory(database, campus_inputs.campus, mode="SIM", web_nav2=True,
                                    nav2_costmap=self.campus_monitor.guard.grid, energy=forecast or self.meter)
            stack.callback(patrol.close)
            patrol.campus_status = self.campus_monitor.status
            if gait:
                patrol.control_version = "M10-MuJoCo-Campus-v3"
        driver = freshness.observer(PatrolNav) if freshness else PatrolNav
        self.driver = driver(self.node, patrol, run_id, live=live, inbox=self.inbox,
                             latest_decision=bool(freshness or self.drive),
                             joint_stop=(lambda: (gait or self.drive).still) if gait or self.drive else None,
                             **({"path_builder": sensors.path} if self.drive else {}))

        if self.inbox is not None:
            stack.callback(self.inbox.close)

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

    def crossing_clear(self, stopped):
        """Require both fresh local evidence and a post-clear global update."""
        o = self.crossing
        guard = self.campus_monitor.guard
        return (o.can_resume(self.steps / 50, stopped)
                and self.campus_monitor.status()["ready"]
                and guard.evidence["stamp_ns"] / 1e9 >= o.cleared_s
                and guard.clear(*o.crossing.tolist()))

    def _move(self, phase, connected, veto, app_deadline_ms=None):
        """Only the guarded receiver can supply velocity. The model can veto it."""
        reader = getattr(self.sensors, "sample_command", None)
        sample, now, issued, expires, self.lease_generation = (
            reader(self.nav) if reader else self.nav.command_with_generation())
        if self.cadence is not None:
            self.cadence.sampled(round(now * 1_000_000))
        self.last_lease = (now, issued, expires)
        driver = self.driver
        p = driver.patrol
        intent = p.state["goal"]
        eligible = (connected and phase == "NAV" and p.state["queue_state"] == "ARMED"
                    and not p.storage_fault and not driver.canceling and intent and driver.goal
                    and identity(intent) == identity(driver.goal))
        if self.lease_trial:
            active = (eligible and not veto and driver.motion.active and driver.motion.mode == driver.motion.AUTO
                      and driver.gen == driver.motion.generation and (obs := driver.observation()) and obs.safe)
            self.lease_trial.check(sample, now, issued, expires, self.lease_generation,
                                   retired=self.nav.sampled_retired, zero_grant=self.nav.sampled_zero,
                                   active_generation=driver.gen if active else 0,
                                   goal_id=intent["id"] if active else None)
        vx, vy, wz = map(float, sample)
        if self.sensors:
            self.authorized = vx, vy, wz
            veto = veto or bool(getattr(self.sensors, "input_fault", ""))
            # Validate the unscaled grant before the obstacle limiter. Only
            # the opt-in SIM owner can accept a matching manual generation.
            m = driver.motion
            auto = (eligible and m.active and m.mode == m.AUTO
                    and 0 < driver.gen == m.generation == self.lease_generation
                    and m.issued_ms <= now < m.expires_ms)
            manual = (not eligible and connected and self.manual
                      and self.manual.permits(self.lease_generation, now, self.authorized))
            if not veto and (not (auto or manual) or not connected or now >= app_deadline_ms):
                return 0., 0., 0.
            vx, vy, wz = (v * self.speed_scale for v in (vx, vy, wz))
        if self.crossing:
            self.authorized = vx, vy, wz
            # A SIM obstacle may only reduce an already authorized velocity.
            self.speed_scale = 0. if veto else self.crossing.speed_scale
            if not 0. <= self.speed_scale <= 1.:
                raise ValueError("invalid crossing speed scale")
            vx, vy, wz = (v * self.speed_scale for v in (vx, vy, wz))
        if veto:
            if self.manual and self.manual.generation:
                self.manual.withdraw(self.blocked_reason or "NAV2_NOT_READY")
            return 0., 0., 0.
        if not any((vx, vy, wz)):
            return vx, vy, wz
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x = self.x + (vx * c - vy * s) / 50
        y = self.y + (vx * s + vy * c) / 50
        cost = p.energy.cost(math.hypot(vx, vy) / 50)
        if phase in ("DOCK", "CHARGING", "UNDOCK") or self.docked:
            self.driver.revoke()
            raise RuntimeError("nonzero guard input during charge")
        # A web request may replace the intent between ticks, before DDS has
        # delivered STOP to the receiver. Manual input can only veto or
        # accept the existing guarded sample, never supply another velocity.
        if self.live and self.manual and eligible and not self.manual.permits_auto(self.lease_generation, now):
            return 0., 0., 0.
        if self.live and not eligible and not self.sensors:
            if not (connected and self.manual and self.manual.permits(
                    self.lease_generation, now, (vx, vy, wz))):
                # The two DDS readers can observe the first grant on different
                # ticks. Veto the unmatched sample without closing a fresh owner.
                if not (connected and self.manual and self.manual.generation):
                    self.driver.revoke()
                return 0., 0., 0.
        if phase == "BRAKE":
            raise RuntimeError("nonzero guard input during charge braking")
        if self.lease_trial and not self.lease_trial.may_move:
            return 0., 0., 0.
        grid_fault = self.campus_monitor.guard.position_fault(x, y) if self.campus_monitor else ""
        if grid_fault:
            self.blocked_reason = grid_fault
        elif self.live and (not p.map.free(x, y) or not p.map._clear((self.x, self.y), (x, y))):
            self.blocked_reason = "UNSAFE_POSITION"
        elif hasattr(p, "step_allowed") and not p.step_allowed((self.x, self.y), (x, y)):
            self.blocked_reason = "INTERVENTION"
        elif self.live and self.devices.power.percentage - cost < RESERVE:
            self.blocked_reason = "BATTERY_RESERVE"
        else:
            self.blocked_reason = ""
            if self.gait is None and self.drive is None:
                if not self.sensors:
                    self.x, self.y = x, y
                    self.yaw += wz / 50
                self.devices.power.percentage = max(0., self.devices.power.percentage - cost)
            return vx, vy, wz
        goal = self.driver.goal
        if self.manual and self.manual.generation:
            self.manual.withdraw(self.blocked_reason)
        else:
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
                    if not self.charge_stalled:
                        power.percentage = min(1., power.percentage + .01)
                return
        if self.docked:
            self.undock_ticks += 1
            if self.undock_ticks >= 10:
                self.docked = False

    def _physics(self, t, command, phase):
        g = self.gait
        before = self.x, self.y
        state = g.step(command, verifying=g.settle is not None and phase == "VERIFY")
        self.x, self.y, self.yaw = float(g.pos[0]), float(g.pos[1]), g.yaw
        after = self.x, self.y
        # Never overwrite measured motion with a prediction, even after STOP.
        guard = self.campus_monitor.guard
        grid_fault = guard.position_fault(*after) if guard.reason == "READY" else ""
        self.grid_expired_during_step = grid_fault == "NAV2_COSTMAP_STALE"
        if (not guard.campus.free(*after) or not guard.campus._clear(before, after)
                or grid_fault == "NAV2_POSITION_BLOCKED"):
            g.fault = g.fault or "UNSAFE_POSITION"
        if self.driver:
            power = self.devices.power
            power.percentage = max(0., power.percentage - self.meter.cost(math.dist(before, after)))
            if power.percentage < RESERVE:
                g.fault = g.fault or "BATTERY_RESERVE"
        self.nav.publish_state(t, g.pos, g.rotation, state["base_lin_vel_b"], state["base_ang_vel_b"])
        # Keep 44c6847's full odom -> trunk -> mlx_lidar chain for M1 and scans.
        # A sibling frame gives Nav2 the yaw-only pose of the same physical body.
        half = g.yaw / 2
        base = _tf(t, ODOM_FRAME, "hn_nav_base", (g.pos[0], g.pos[1], 0.),
                   (0., 0., math.sin(half), math.cos(half)))
        self.nav._tf.publish(TFMessage(transforms=[base]))
        self.status.publish(self.estimator.update(state, t))
        # The 20 Hz scan alternates 3 and 2 ticks on the 50 Hz policy clock.
        if self.steps * 2 // 5 != (self.steps - 1) * 2 // 5:
            points, obstacles = g.scan()
            if self.crossing:
                static = len(points), int(obstacles.sum())
                points, obstacles = self.crossing.scan(t, g.lidar, g.pos, g.rotation, points, obstacles)
                g.points += len(points) - static[0]
                g.obstacles += int(obstacles.sum()) - static[1]
                if self.crossing.blocked:
                    self.crossing_pending = True
            self.nav.publish_scan(t, points, obstacles)
        # Preserve an expiry during integration as a live-map fault. The original
        # input has already been integrated, so revoke now and veto the next tick.
        return g.fault or grid_fault

    def step(self, drive=True, *, connected=True, app_deadline_ms=None):
        cadence = self.cadence
        release = cadence.wait() if cadence else None
        end = cadence.next_ns / 1e9 if cadence else time.monotonic() + .02
        timing = self.timing
        if timing:
            timing.begin(self.steps + 1, deadline_s=end, release_ns=release)
        if cadence:
            delivered = self.inbox.drain()
            self.service = dict(separate=True, delivered=delivered, late_ns=cadence.late_ns,
                                skipped=cadence.skipped, failed=bool(self.inbox.failure))
            if timing:
                timing.mark("handoff")
        for name, proc in self.procs.items():
            if proc.poll() is not None:
                raise RuntimeError(f"{name} exited with {proc.returncode}")
        if self.solitary:
            self.graph()
        if timing:
            timing.mark("graph_done")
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
        if self.inbox is not None and self.inbox.failure:
            fault = self.blocked_reason = "SIM_RECEIVER_FAULT"
        if self.gait and self.gait.fault:
            fault = self.gait.fault
        if self.crossing and self.crossing.blocked and not fault:
            fault = "MOVING_OBSTACLE"
        if self.sensors:
            d = self.driver
            before = self.sensors.estimator.status(t)
            self.speed_scale = before["speed_scale"]
            intent = None if not d else dict(phase=phase, run=d.patrol.state["run_id"],
                                             queue=d.patrol.state["queue_state"],
                                             selected=(d.patrol.state["goal"] or {}).get("id"),
                                             attempt=d.patrol.state["attempt"], generation=d.gen,
                                             goal=d.goal and d.goal["id"], connected=connected,
                                             deadline_ms=app_deadline_ms, canceling=d.canceling)
            if self.drive:
                fault = self.drive.fault or fault
            if not before["ready"]:
                fault = fault or before["reason"]
        if self.driver is None:
            if any(self.nav.command()):
                raise RuntimeError("unexpected motion before admission")
            vx, vy, wz = 0., 0., 0.
        else:
            if timing:
                timing.mark("sample")
            vx, vy, wz = self._move(phase, connected, veto=bool(fault), app_deadline_ms=app_deadline_ms)
            fault = fault or getattr(self.sensors, "input_fault", "")
            if self.lease_trial and self.lease_trial.fault and not fault:
                fault = self.blocked_reason = self.lease_trial.fault
        if self.gait:
            if self.freshness and self.driver:
                (vx, vy, wz), veto = self.freshness.before(self.driver, (vx, vy, wz), self.last_lease[2])
                if veto and not fault:
                    if veto == "MOTION_LEASE_EXPIRED":
                        self.lease_trial.latch_at_use(self.freshness.snapshot["window_ns"])
                    fault = self.blocked_reason = veto
                    self.driver.revoke()
                    self.freshness.revoked(veto)
            if self.turn:
                goal = self.driver.patrol.state["goal"] if self.driver else None
                returning = phase == "NAV" and bool(goal) and goal["name"] == "HOME"
                vx, vy, wz = self.turn.apply((vx, vy, wz), returning, self.lease_generation if self.driver else 0)
            self.policy_input = vx, vy, wz
            physical_fault = self._physics(t, self.policy_input, phase)
            # A rejected proposal uses stand. A fault discovered only after
            # integration must not erase the input that led to the measured pose.
            vx, vy, wz = map(float, self.gait.readback["command"])
            if physical_fault:
                fault = self.blocked_reason = physical_fault
            elif self.crossing and self.crossing.blocked and not fault:
                # The scan represents the end of this integration period.
                # Cancel now, retaining the velocity used before the detection.
                fault = "MOVING_OBSTACLE"
        elif self.sensors:
            if self.drive:
                fault = self.sensors.integrate(self, (vx, vy, wz), intent, fault)
                vx, vy, wz = self.drive.command
                if timing:
                    timing.mark("publish")
            else:
                pose, twist = self.sensors.measure(self.steps, (vx, vy, wz))
                self.x, self.y, self.yaw = pose
                self._planar_state(t, *twist)
            self.sensors.publish(self.nav, t)
            after = self.sensors.estimator.status(t)
            if not after["ready"]:
                fault = fault or after["reason"]
        else:
            self._planar_state(t, vx, vy, wz)
        self.commands.append([k / 50, vx, vy, wz])
        self._charger(phase, connected and not fault)
        if k % 3 == 0:
            if not self.gait and not self.sensors:
                self.nav.publish_scan(t, np.array([[3., 0., -.4]]), [False])
            self.devices.publish(Time(sec=self.steps // 50, nanosec=self.steps % 50 * 20_000_000))
        if drive:
            if timing:
                timing.mark("patrol")
            self.driver.step(connected=connected, applied=(vx, vy, wz),
                             docked=self.docked, charging=self.charging, app_deadline_ms=app_deadline_ms,
                             nav_fault=fault)
            if self.freshness:
                self.freshness.assessed(self.driver.observation_ms)
        if self.lease_trial:
            d = self.driver
            self.step_done_ns = time.monotonic_ns()
            self.source_ms = d.source_times()
        self.spins = 0
        if cadence:
            if timing:
                timing.mark("control_done")
        else:
            self._spin_until(end, timing)
        d = self.driver
        if timing:
            timing.serviced(self)
        if self.sensors:
            self.sensors.record(self, intent, before)
        if d is None:
            return
        self.measured.append([t, self.x, self.y, self.yaw, d.motion.reason, d.diag.get("reason", ""),
                              d.motion.generation, d.motion.mode, d.assessment.stop_confirmed])

    def _spin_until(self, end, timing):
        """Only legacy rigs and the stationary startup own a foreground executor."""
        if timing:
            timing.mark("spin")
            last_timeout = None
        while (remaining := end - time.monotonic()) > 0:
            if timing:
                last_timeout = remaining
            rclpy.spin_once(self.node, timeout_sec=remaining)
            self.spins += 1
        if timing:
            timing.spun(last_timeout)
        if self.top_up:
            self.service = self.top_up(lambda: rclpy.spin_once(self.node, timeout_sec=0.), self.spins)
            self.spins += self.service["polls"]
        elif self.lease_trial and not self.spins:
            # Even a late SIM tick must service pending state updates. Never
            # wait for a message or extend any freshness or velocity deadline.
            rclpy.spin_once(self.node, timeout_sec=0.)
            self.spins = 1
        if self.inbox is not None:
            self.inbox.drain()

    def sensor_stop_confirmed(self):
        """A motion stop can be measured even when M1 has latched a pose fault."""
        return (not self.drive or self.drive.still) and self._stationary_and_released()

    def fault_shutdown_confirmed(self):
        """Only the disconnected console may use this evidence to finish a failed trial."""
        return bool(self.drive and self.drive.fault_hold_settled() and self._stationary_and_released())

    def final_veto_shutdown(self):
        """SIM evidence only. Never feeds a normal stop, posture or restart permit."""
        if not getattr(self.drive, "final_veto_reason", None):
            return None
        return veto_shutdown(self.drive, self.driver, self.nav.sampled_decision,
                             released=self._stationary_and_released())

    def _stationary_and_released(self):
        d = self.driver
        return bool(self.sensors and d and self.commands and stationary_and_released(
            d.source_times(), ms(), self.commands[-1][1:], goal=d.goal,
            canceling=d.canceling or d.cancel_unconfirmed, active=d.motion.active,
            stop_confirmed=d.assessment.stop_confirmed))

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
        if self.inbox is not None:
            from receive_cadence import Cadence
            # Phase once, halfway between periodic guard publications while stationary.
            # Subsequent ticks never follow a callback, an individual grant or its expiry.
            self.inbox.start(self.node)
            self.cadence = Cadence()
            self.cadence.align(d.motion.issued_ms * 1_000_000)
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
