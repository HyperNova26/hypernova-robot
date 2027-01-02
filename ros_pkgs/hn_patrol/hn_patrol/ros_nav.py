# SPDX-License-Identifier: Apache-2.0
"""SIM-only Patrol ↔ Nav2 adapter. Only the 50 Hz caller mutates patrol state."""
from dataclasses import replace
import math
import os
import time

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from hn_interfaces.msg import RobotState, RunTarget, Validity
from hn_sim_interfaces.msg import GuardAssessment, Motion, Request
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from rclpy.action import ActionClient

from .approach import goal_checker
from .assessment import Assessment
from .control import STATE_VALID_MS, keyboard


DECISION_DEPTH = 10
LATEST_DEPTH = 1


def ms():
    return time.monotonic_ns() // 1_000_000


def identity(goal):
    return goal["id"], goal["run_id"], goal["attempt"]


def approved_path(goal):
    """Densify each approved segment, preserving order, corners and terminal heading."""
    path = Path()
    path.header.frame_id = "pair360_map"
    points = goal["path"]
    if not points or math.dist(points[-1], (goal["x"], goal["y"])) > 1e-6:
        raise ValueError("path does not end at the mandatory goal")

    def append(x, y, yaw):
        if not all(map(math.isfinite, (x, y, yaw))):
            raise ValueError("nonfinite path")
        pose = PoseStamped(header=path.header)
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        path.poses.append(pose)

    yaw = 0.
    for (x, y), (u, v) in zip(points, points[1:]):
        n = math.ceil(math.hypot(u - x, v - y) / .05)
        if not n:
            continue
        yaw = math.atan2(v - y, u - x)
        for i in range(n):
            append(x + (u - x) * i / n, y + (v - y) * i / n, yaw)
    append(*points[-1], yaw if goal["yaw"] is None else goal["yaw"])
    return path


class PatrolNav:
    """Only a terminal Nav2 result and fresh measured stop allow another owner."""

    def __init__(self, node, patrol, run_id, *, live=False, joint_stop=None, latest_decision=False,
                 path_builder=approved_path, inbox=None):
        if (os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" or os.getenv("ROS_STATIC_PEERS")
                or int(os.getenv("ROS_DOMAIN_ID", "0")) <= 0 or not 0 < run_id < 2**32
                or node.get_fully_qualified_name() != "/hn_patrol" or patrol.mode != "SIM"):
            raise ValueError("M5 requires a dedicated localhost SIM domain and /hn_patrol")
        self.node, self.patrol, self.run = node, patrol, run_id
        self.follow = ActionClient(node, FollowPath, "/follow_path")
        self.requests = node.create_publisher(Request, "/sim/m5/request", 32)
        self.diag, self.robot, self.motion = {}, None, Motion()
        self.assessment = Assessment()
        self._receive = inbox.stamped if inbox is not None else lambda handler: handler
        node.create_subscription(GuardAssessment, "/sim/guard/assessment", self._receive(self._assessment), 1)
        node.create_subscription(DiagnosticArray, "/sim/guard/diagnostics", self._receive(self._health), 1)
        node.create_subscription(RobotState, "/sim/guard/robot_state", self._receive(self._robot), 1)
        # This reader only observes patrol state. The independent velocity
        # receiver must still process grants and withdrawals in order.
        self.decision_received_ns = 0
        self.decision_reader = node.create_subscription(
            Motion, "/sim/m5/decision", self._receive(self._decision), LATEST_DEPTH if latest_decision else DECISION_DEPTH)
        self.gen = self.seq = self.observed = 0
        self.goal = self.pending = self.handle = self.result = None
        self.canceling = self.cancel_requested = False
        self.cancel_unconfirmed = False
        self.last_feedback = self.started = self.sent = 0
        self.live = live
        self.station_available = True
        self.joint_stop = joint_stop
        self.path_builder = path_builder
        self.last_app = self.actions = self.canceled = self.feedback_count = 0
        self.events = []

    def _assessment(self, msg, received_ns=None):
        self.assessment = self.assessment.receive(msg, ms() if received_ns is None else received_ns // 1_000_000)

    def _health(self, msg, received_ns=None):
        self.diag = {v.key: v.value for v in msg.status[0].values} if len(msg.status) == 1 else {}

    def _robot(self, msg, received_ns=None):
        self.robot, self.observed = msg, ms() if received_ns is None else received_ns // 1_000_000

    def _decision(self, msg, received_ns=None):
        if msg.run_id == self.run and msg.seq > self.motion.seq:
            self.decision_received_ns = time.monotonic_ns() if received_ns is None else received_ns
            self.motion = msg

    def source_times(self):
        return self.observed, self.assessment.assessed_steady_ms, self.motion.issued_ms

    def observation(self, connected=True, applied=None):
        from .engine import Observation
        r, d, now = self.robot, self.assessment, ms()
        self.observation_ms = now
        if r is None:
            return None
        ok = (r.run_target.value == RunTarget.SIM and r.header.frame_id == "pair360_map"
              and r.pose_validity.value == r.twist_validity.value == r.battery_validity.value == Validity.VALID
              and r.ready_to_walk and d.current(now) and 0 <= now - self.observed < STATE_VALID_MS
              and 0 < self.motion.issued_ms <= now and now - self.motion.issued_ms < STATE_VALID_MS)
        q, p = r.pose.orientation, r.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        choice = self.motion.twist
        fault = d.reason if not d.eligible and d.reason else "STATE_STALE"
        stopped = ok and d.stop_confirmed
        if self.joint_stop is not None:
            stopped = stopped and self.joint_stop()
        return Observation(x=p.x, y=p.y, yaw=yaw, speed=math.hypot(r.twist.linear.x, r.twist.linear.y),
                           angular_speed=r.twist.angular.z, stopped=stopped, station_available=self.station_available,
                           soc=float(r.battery_ratio) if math.isfinite(r.battery_ratio) else None,
                           safe=ok, connected=connected, fault="" if ok else ("STATE_STALE" if fault == "READY" else fault),
                           control={Motion.AUTO: "AUTO", Motion.TELEOP: "TELEOP"}.get(self.motion.mode, "NONE"),
                           command=applied if applied is not None else (choice.linear.x, choice.linear.y, choice.angular.z))

    def request(self, kind, *, pressed=False, vx=0., vy=0., wz=0., issued_ms=None):
        self.seq += 1
        msg = Request(run_id=self.run, generation=self.gen, seq=self.seq,
                      issued_ms=ms() if issued_ms is None else issued_ms,
                      kind=kind, deadman=pressed)
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
        self.requests.publish(msg)

    def teleop_keys(self, keys, *, deadman, generation, issued_ms, speed=None):
        """Submit an input sample to M3 without acquiring, refreshing APP or re-dating it."""
        if type(generation) is not int or generation != self.gen or generation <= 0:
            return False
        if type(issued_ms) is not int or not 0 < issued_ms < 2**64:
            raise ValueError("invalid keyboard timestamp")
        pressed, (vx, vy, wz) = keyboard(keys, deadman=deadman, speed=speed)
        self.request(Request.TELEOP, pressed=pressed, vx=vx, vy=vy, wz=wz, issued_ms=issued_ms)
        return True

    def acquire_manual(self):
        self.acquire(Motion.TELEOP)

    def manual_app(self, generation, issued_ms):
        """Keep the browser ticket timestamp even when the queue has no Nav2 goal."""
        if generation != self.gen or issued_ms < self.started or issued_ms <= self.last_app:
            return False
        self.request(Request.APP, issued_ms=issued_ms)
        self.last_app = issued_ms
        return True

    def acquire(self, mode):
        obs = self.observation()
        if mode not in (Motion.AUTO, Motion.TELEOP):
            raise ValueError("unknown authority")
        if mode == Motion.TELEOP and self.patrol.snapshot()["queue_state"] != "HELD":
            raise RuntimeError("pause the patrol before manual control")
        if self.goal or self.canceling or self.motion.mode != Motion.NONE or not obs or not obs.stopped:
            raise RuntimeError("handoff requires a terminal goal and a fresh measured stop")
        self.gen += 1
        self.started = ms()
        self.last_app = 0
        self.request(Request.ACQUIRE_AUTO if mode == Motion.AUTO else Request.ACQUIRE_TELEOP,
                     issued_ms=self.started)

    def _event(self, event, *, checker=None, error_code=None):
        stamp = self.robot.header.stamp
        entry = dict(event=event, elapsed_ms=ms() - self.started, generation=self.gen,
                     sim_time_s=stamp.sec + stamp.nanosec / 1e9,
                     name=self.goal["name"], identity=identity(self.goal))
        if type(error_code) is int and 0 < error_code <= 65535:
            # Preserve the raw action result, never infer a code from a timeout or log text.
            entry["follow_path_error"] = error_code
        if checker is not None:
            entry["goal_checker"] = checker
        self.events.append(entry)
        self.actions += int(event == "FollowPath")
        self.canceled += int(event == "canceled")
        if self.live:
            del self.events[:-64]
            if not self.patrol.storage_fault:
                # A late cancel result must stay attached to its original run.
                with self.patrol.transaction():
                    self.patrol.record_nav_event(self.goal["run_id"], entry)

    def revoke(self):
        # STOP must not wait on action/service acknowledgements or storage.
        self.request(Request.STOP)
        if self.goal and not self.canceling:
            self._event("revoke")
            self.canceling = True
            self.cancel_started = ms()
        self._drain()

    def _drain(self):
        if not self.canceling:
            return
        if self.live and not self.cancel_unconfirmed and ms() - self.cancel_started >= 1500:
            # A timeout is never a terminal result. Keep the old identity until
            # Nav2 answers, even when the action server cannot be reached.
            self.cancel_unconfirmed = True
            self._event("cancel unconfirmed")
        if self.pending and not self.pending.done():
            return
        self._accept()
        if self.result and not self.result.done():
            if not self.cancel_requested:
                self.handle.cancel_goal_async()
                self.cancel_requested = True
            return
        if self.result:
            self._event("canceled" if self.result.result().status == GoalStatus.STATUS_CANCELED
                        else "late terminal ignored")
        self._clear()

    def _clear(self):
        self.goal = self.pending = self.handle = self.result = None
        self.canceling = self.cancel_requested = False
        self.cancel_unconfirmed = False

    def _accept(self):
        if self.pending and self.pending.done() and not self.handle:
            self.handle = self.pending.result()
            if self.handle.accepted:
                self.result = self.handle.get_result_async()
                self.last_feedback = ms()

    def _feedback(self, gen, msg, received_ns=None):
        if (self.goal and self.gen == gen and not self.canceling
                and math.isfinite(msg.feedback.distance_to_goal) and math.isfinite(msg.feedback.speed)):
            self.last_feedback = ms() if received_ns is None else received_ns // 1_000_000
            self.feedback_count += 1

    def _finish(self, success, reason, *, error_code=None):
        key = identity(self.goal)
        self._event(reason, error_code=error_code)
        if self.result and self.result.done():
            self.request(Request.STOP)
            self._clear()
        else:
            self.revoke()
        self.patrol.arrive(*key, success=success)

    def step(self, connected=True, applied=None, *, docked=None, charging=None, app_deadline_ms=None,
             nav_fault=""):
        if self.live:
            now = ms()
            connected = connected and type(app_deadline_ms) is int and now < app_deadline_ms <= now + 1500
        obs = self.observation(connected, applied)
        if not obs:
            return self.revoke()
        obs = replace(obs, docked=docked, charging=charging, stopped=obs.stopped and not self.canceling,
                      nav_fault=nav_fault)
        if (nav_fault or not obs.safe or not connected) and (self.goal or self.motion.mode != Motion.NONE):
            self.revoke()
        try:
            goal = self.patrol.tick(obs)
        except Exception:
            self.revoke()
            raise
        self._drain()
        if self.canceling or nav_fault or not obs.safe or not connected:
            return
        if self.goal and (not goal or identity(goal) != identity(self.goal)):
            return self.revoke()
        if not goal:
            return
        if not self.goal:
            if not obs.stopped or self.motion.mode != Motion.NONE:
                return
            self.acquire(Motion.AUTO)
            self.goal = goal
            self._event("acquire")
        if self.motion.generation != self.gen or self.motion.mode != Motion.AUTO:
            if self.motion.generation == self.gen or ms() - self.started >= 400:
                self._finish(False, "authority lost")
            return
        if self.live:
            # Only an operator heartbeat for this generation can arm a path.
            # Preserve the original ticket time. Polling and transport delay
            # must never extend the browser's 1500 ms lease at the guard.
            issued = app_deadline_ms - 1500
            if issued < self.started:
                return
            if issued > self.last_app:
                self.request(Request.APP, issued_ms=issued)
                self.last_app = issued
        else:
            self.request(Request.APP)  # Standalone M5 fixture
        if not self.pending:
            path = self.path_builder(goal)
            checker = goal_checker(goal, measured_joints=self.joint_stop is not None,
                                   drawn_route=getattr(self.patrol, "drawn_routes", False))
            command = FollowPath.Goal(path=path, controller_id="FollowPath", goal_checker_id=checker,
                                      progress_checker_id="progress_checker")
            gen = self.gen
            feedback = self._receive(lambda msg, ns=None: self._feedback(gen, msg, ns))
            self.pending = self.follow.send_goal_async(command, feedback_callback=feedback)
            self.sent = ms()
            self._event("FollowPath", checker=checker)
        self._accept()
        if not self.handle:
            if ms() - self.sent >= 1500:
                self._finish(False, "accept timeout")
        elif not self.handle.accepted:
            self._finish(False, "rejected")
        elif self.result.done():
            reply = self.result.result()
            success = reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.error_code == 0
            self._finish(success, "succeeded" if success else "aborted", error_code=reply.result.error_code)
        elif ms() - self.last_feedback >= 500:
            self._finish(False, "feedback stale")
        else:
            self.request(Request.PERMIT)
