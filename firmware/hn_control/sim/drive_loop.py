# SPDX-License-Identifier: Apache-2.0
"""One M26 SIM controller. No device, socket, truth-pose servo or learned actor."""
import math

import numpy as np

from check_hyper_joint_limits import violations
from hn_policy.session import KD, KP, NOMINAL, SLOTS, Permit, Session
from hn_policy.limits import profile
from hn_runtime.motion import MotionOwner
from motor_loop import brake_sweep, emergency, exchange
from robot_world import PERIOD, START, STEP, require
from stop_scenario import Scenario, StopWorld
from passive_support import CatchWorld
from if12_feedback import R7, decode_feedback

LIMITS = profile()
BOARD = "R7"
ZERO = (0., 0., 0.)


class StraightTrot:
    """A signed step request on a straight test strip, not a velocity tracker."""
    hardware_revision, kp, kd, joints = "v1", KP, KD, SLOTS

    def reset(self):
        self.filtered = np.zeros(12)
        self.last = np.array(NOMINAL)
        self.anchor = None
        self.steps = 0

    def act(self, state):
        vx, vy, wz = state["command"]
        if "dq" not in state:
            require(not any(state["command"]), "nonzero bootstrap")
            return self.last
        require(not vy and (vx or not wz), "straight motion only")
        target = np.array(NOMINAL)
        if vx:
            # M23 forward fixture and its reverse counterpart. A separate
            # supervisor requires physical standstill between opposite signs.
            phase = self.steps / 50.
            self.steps += 1
            amp = .5 * (1. - math.cos(math.pi * min(1., phase/.4)))
            scale = state["stride_scale"]
            require(scale in (.7, 1.), "invalid stride scale")
            amp *= scale
            wave = amp * np.array([1., -1., -1., 1.]) * math.cos(6*math.pi*phase)
            target[1::3] += (.07*amp + .12*wave) if vx > 0 else (-.09*amp - .24*wave)
            target[2::3] += (.30 if vx > 0 else .12)*wave
            self.anchor = None
        elif self.steps:
            # A scheduled waypoint dwell stays inside the walking policy.
            # Safety holds instead close the actor entirely via request_hold.
            self.anchor, self.steps, self.idle = self.last, 0, 0
            self.filtered.fill(0.)
        if self.anchor is not None:
            self.idle += 1
            target += .5 * (1. + math.cos(math.pi * min(1., self.idle/10.))) * (self.anchor-target)
        self.filtered = .5*self.filtered + .5*np.asarray(state["dq"])
        rate = np.where(np.abs(self.filtered) > .055, self.filtered, 0.)
        self.last = target - (.02 if self.anchor is None else .04)*np.clip(rate, -1., 1.)
        return self.last


class Drive:
    """A single firmware boot. Track the physical response even after revocation."""
    device_session = R7
    board = BOARD

    def __init__(self, root, scene, station, call, *, crc=False, record=True, catch=None, load=0., policy=None):
        spec = Scenario(load=load)
        self.world = (StopWorld(root, spec, scene=scene, station=station) if catch is None else
                      CatchWorld(root, spec, scene=scene, station=station, catch=catch))
        self.call, self.crc, self.record = call, crc, record
        self.now = START - 2000
        self.session = self._controller(root, policy)
        self.allow_turn = bool(getattr(policy, "allow_turn", False))
        self.allow_lateral = bool(getattr(policy, "allow_lateral", False))
        require(call("boot", self.now)["ok"], "boot")
        self.report = call("report", self.now)
        require(self.report["ok"] and not self.report["valid"], "invalid boot feedback")
        self.now = START
        self.halt = self.event = self.first = None
        self.fault = ""
        self.support_failure = ""
        self.last_sample = self.last_grid = START
        self.quiet = self.seq = 0
        self.owner = MotionOwner()
        self.command = ZERO
        self.state = "STANDING"

    def _controller(self, root, policy):
        session = Session(1, clock=lambda: self.now // 1000)
        session.install(StraightTrot() if policy is None else policy, 1, stopped=True, assessed_ms=self.now // 1000)
        return session

    @property
    def generation(self):
        return self.owner.generation

    @property
    def direction(self):
        return self.owner.direction

    @property
    def still(self):
        return self.quiet >= 401 and not self.halt and not self.fault and self.command == ZERO

    def fault_hold_settled(self):
        """Shutdown evidence only. Never satisfy the healthy stop used for motion."""
        if (self.fault != "UNSUPPORTED_MOTION" or self.halt is not None or self.event is None
                or self.now - self.event < 5_000_000 or self.command != ZERO or self.support_failure
                or self.last_sample != self.now or self.last_grid != self.now or self.quiet < 401):
            return False
        # A rejected direction keeps the stance loop alive. Confirm the last
        # complete round independently of the SIM body's contact and speed checks.
        try:
            feedback = decode_feedback(self.report, self.seq + 1, self.now, session=self.device_session)
        except ValueError:
            return False
        return all(abs(rate) <= .02 for rate in feedback.dq)

    def _observe(self, samples):
        for us, pose, v, q, dq, _, _, internal, contact, feet in samples:
            if (not isinstance(us, (int, np.integer)) or us <= self.last_sample or
                    any(np.shape(x) != (n,) or not np.isfinite(x).all()
                    for x, n in ((pose, 7), (v, 6), (q, 12), (dq, 12))) or
                    abs(np.linalg.norm(pose[3:])-1.) >= 1e-5 or
                    not isinstance(feet, (int, np.integer)) or not 0 <= feet <= 15):
                self.quiet = 0
                self.support_failure = self.support_failure or "INVALID"
                self.fault = self.fault or "SUPPORT_INVALID"
                continue
            self.last_sample = us
            if internal or contact or violations(LIMITS, dict(zip(SLOTS, q)), "command"):
                self.support_failure = self.support_failure or "UNSAFE"
                self.fault = self.fault or "PHYSICAL_LIMIT"
            if us % STEP:
                continue
            if us != self.last_grid + STEP:
                self.quiet = 0
                self.support_failure = self.support_failure or "INVALID"
                self.fault = self.fault or "SUPPORT_INVALID"
                continue
            self.last_grid = us
            w, x, y, z = pose[3:]
            vx = (1-2*y*y-2*z*z)*v[0] + 2*(x*y+w*z)*v[1] + 2*(x*z-w*y)*v[2]
            vy = 2*(x*y-w*z)*v[0] + (1-2*x*x-2*z*z)*v[1] + 2*(y*z+w*x)*v[2]
            quiet = (feet == 15 and math.hypot(vx, vy) < .02 and abs(v[2]) < .02
                     and np.max(np.abs(v[3:])) < .05 and np.max(np.abs(dq)) <= .02)
            self.quiet = self.quiet + 1 if quiet else 0

    def stop_observation(self):
        """Independent SIM observation. It can never replace lost drive feedback."""
        if not self.halt:
            return None
        status = self.support_failure or ("SUPPORTED" if self.quiet >= 401 else
                                         "TIMEOUT" if self.now-self.event >= 5_000_000 else "PENDING")
        return dict(source="SIM_OBSERVER", state=status, restart_allowed=False,
                    passive_model=isinstance(self.world, CatchWorld),
                    brake_axes=self.halt["brake_answered"].bit_count(),
                    accepted=self.halt["accepted"], confirmed=self.halt["confirmed"])

    def _motor_fault(self, now):
        return ("crc" if self.crc and self.first is not None and now-self.first == 1_200_000
                and any(self.command) else "")

    def _command(self, command, generation, terminal, *, manual=False):
        if self.halt or self.event is not None:
            require(not any(command), "motion after terminal hold")
            return ZERO
        try:
            if self.owner.admit(command, generation, manual=manual, stopped=self.still,
                                allow_turn=self.allow_turn, allow_lateral=self.allow_lateral,
                                inhibited=terminal or bool(self.fault)):
                if self.first is None:
                    self.first = self.now
                return command
        except ValueError:
            self.fault = "UNSUPPORTED_MOTION"
        if (terminal or self.fault) and self.first is not None:
            self.session.request_hold()
            self.event = self.now
        return ZERO

    def begin_round(self, ttl_ms, stride_scale):
        """Admit the current command before the first simulated motor transfer."""
        require(not self.halt, "round after halt")
        now = self.now
        self.seq += 1
        ms = now // 1000
        ttl = ttl_ms if any(self.command) else 40
        require(23 <= ttl <= 40, "insufficient original lease")
        grant = Permit(1, 1, self.seq, ms, ms + ttl, 1, self.command)
        prev = self.report
        if self.seq > 1:
            require(prev["valid"] and prev["confirmed"] == self.seq - 1, "missing 12-axis feedback")
        proposal = self.session.infer(grant, observed_ms=prev["sample_ms"] if self.seq > 1 else ms,
                                      state={"dq": np.asarray(prev["dq"], dtype=float),
                                             "stride_scale": stride_scale} if self.seq > 1 else {})
        result = self.call("begin", now, self.seq, now, grant.expires_ms*1000, *proposal.position)
        require(result["ok"] and result["accepted"] == self.seq and
                result["deadline_ms"] == grant.expires_ms - 2, "IF-12 admission")

    def step(self, command, generation, terminal, ttl_ms, stride_scale, *, manual=False):
        w, now = self.world, self.now
        offset = len(w.samples)
        self.command = self._command(command, generation, terminal, manual=manual)
        if not self.halt:
            self.begin_round(ttl_ms, stride_scale)
        if not self.halt:
            fault = self._motor_fault(now)
            end, reply = exchange(w, self.call, now, fault=fault)
            if reply["stop"]:
                self.session.revoke()
                bad_sample = reply["stop"] == 12 and reply.get("detail") == 7
                require(bad_sample or (fault, reply["stop"]) in (("crc", 12), ("disconnect", 7)),
                        "unexpected motor stop")
                if isinstance(w, CatchWorld):
                    w.trip(end)
                if bad_sample:
                    self.fault = "MOTOR_RANGE"
                    # The board has already withdrawn authority. Never send a
                    # new CUT or replace the original failed axis and reason.
                    at = brake_sweep(w, self.call, end + 250)
                    self.halt = dict(self.call("evidence", at), reason=self.fault, us=end)
                else:
                    self.halt = emergency(w, self.call, end, fault, reply, fault == "disconnect")
                    self.fault = "MOTOR_CRC" if fault == "crc" else "MOTOR_DISCONNECT"
                self.quiet, self.event = 0, now
            else:
                self.report = self.call("report", end)
                require(self.report["ok"] and self.report["valid"] and
                        self.report["applied"] == self.seq, "host feedback")
        else:
            self.service_halt(now)
        self.now += PERIOD
        w.advance(self.now)
        self._observe(w.samples[offset:])
        if self.last_grid != self.now:
            self.support_failure = self.support_failure or "INVALID"
            self.fault = self.fault or "SUPPORT_INVALID"
        if not self.record:
            w.samples.clear()
            w.targets.clear()
            w.wire.clear()
        self.state = ("FAULT" if self.fault else "WALKING" if any(self.command) else
                      "STANDING" if self.first is None else "SUPPORTED" if self.still else "SETTLING")

    def service_halt(self, now):
        if self.event != now:
            require(not self.call("send", now)["tx"], "motion after firmware stop")

    def status(self):
        d, w = self.world.data, self.world
        return dict(board=self.board, seq=self.seq, feedback_axes=0 if self.halt else 12,
                    stopped=self.still, state=self.state, height_m=float(d.qpos[2]),
                    speed_mps=math.hypot(*d.qvel[:2]), max_joint_speed=float(np.max(np.abs(d.qvel[w.v]))),
                    fault=self.fault, simulation_only=True, terminal=self.event is not None)
