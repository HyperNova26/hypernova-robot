# SPDX-License-Identifier: Apache-2.0
"""Connect the HYPER supervisor to one simulated board, free body and recorded clocks."""
import time

import numpy as np

from hn_policy.session import KD, KP, SLOTS
from hn_runtime.supervisor import ControlWindow, Posture, PosturePermit, PreDispatchVeto, Supervisor
from motor_loop import ALL, brake_sweep, emergency, exchange
from robot_world import PERIOD, require
from drive_loop import Drive, ZERO
from steering_gait import SteeringTrot
from omni_gait import OmniTrot
from policy_observation import JOINTS, Observations
from if12_feedback import SESSIONS, decode_feedback


class Fixture:
    """Adapt older SIM fixtures to the v1 observation order and named output contract."""
    kp, kd, hardware_revision = KP, KD, "v1"

    def __init__(self, gait):
        self.gait = gait
        self.name = type(gait).__name__
        self.joints = SLOTS
        self.order = [JOINTS.index(key) for key in SLOTS]

    def reset(self):
        self.gait.reset()

    def act(self, state):
        return self.gait.act(dict(command=state["command"], dq=state["joint_vel"][self.order],
                                  stride_scale=self.scale))


def patrol_actor(mode):
    return Fixture(SteeringTrot() if mode == 1 else OmniTrot())


def control_window(row, run_id, session):
    """Translate the recorded host boundary. A pre-start tick has no intent."""
    intent = row["intent"] or {}
    return ControlWindow(start_ns=row["window_ns"], run_id=run_id, generation=row["generation"],
                         intent_generation=intent.get("generation", 0), connected=intent.get("connected", False),
                         canceling=intent.get("canceling", True), deadline_ms=intent.get("deadline_ms", 0),
                         manual=row["manual"], manual_until_ms=row["manual_until_ms"],
                         limit_ms=row["limit_ms"], source_ms=tuple(row["source_ms"]),
                         lease=tuple(row["lease"]), authorized=tuple(row["authorized"]), session=session)


class _BoardStopped(ValueError):
    """The MCU had already retired motion before this admission."""


def _local_round(status, previous, rounds):
    """Evidence after a complete local round. Never use the last host report."""
    return (status.get("ok") is True and status.get("stop") == 14
            and status.get("accepted") == status.get("confirmed") == previous
            and status.get("completed") == rounds and status.get("motion_state") in (1, 2)
            and status.get("failed_slot") == 255 and status.get("detail") == 0
            and status.get("fresh_axes") == ALL and status.get("fault_axes") == 0
            and status.get("local_active") is True and status.get("inhibited") is False
            and status.get("brake_sent") == status.get("brake_answered") == status.get("brake_failed") == 0
            and status.get("catch_requested") is False and status.get("restart_allowed") is False
            and status.get("support_confirmed") is False)


class PolicyDrive(Drive):
    """A recorded host window and a separate MCU clock, joined only by remaining TTL."""
    def _controller(self, root, policy):
        self.board = self.call.board
        require(self.board in SESSIONS, "unsupported SIM policy drive")
        self.device_session = SESSIONS[self.board]
        return Supervisor(Observations(root, self.world), patrol_actor if policy is None else policy,
                          session=self.device_session)

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.allow_turn = self.allow_lateral = True
        self.monitored = False
        self.hold_timed_out = False
        self.final_veto_reason = None
        self._veto = None

    def monitor_supply(self):
        """Select monitored handover and bus-off support before the first round.

        Both safety and power inputs are sampled from boot in either SIM mode.
        """
        require(not self.seq and not self.monitored and self.call("supply", self.now)["ok"],
                "invalid supply setup")
        self.monitored = True

    def cycle(self, row, command, scale, *, run_id, receiver, commit, finished=time.monotonic_ns):
        self.row, self.commit, self.finished = row, commit, finished
        self.run_id, self.receiver = run_id, receiver
        self.evidence = dict(run_id=run_id, receiver=receiver)
        self.step(tuple(command), row["generation"], row["terminal"], row["ttl_ms"], scale,
                  manual=bool(row["manual"]))
        return self.evidence

    def send(self, ttl, position):
        deadline = self.now + ttl*1000
        self.row["ttl_ms"] = ttl
        result = self.call("begin", self.now, self.seq, self.now, deadline, *position)
        if self.monitored and result["stop"] in (2, 3):
            raise _BoardStopped("INTERLOCK" if result["stop"] == 2 else "LINK_FAULT")
        require(result["ok"] and result["accepted"] == self.seq and
                result["deadline_ms"] == deadline//1000 - 2, "IF-12 admission")

    def begin_round(self, ttl_ms, stride_scale):
        self.seq += 1
        try:
            feedback = (decode_feedback(self.report, self.seq, self.now, session=self.device_session)
                        if self.seq > 1 else None)
            if isinstance(self.session.actor, Fixture):
                self.session.actor.scale = stride_scale
            window = control_window(self.row, self.run_id, self.device_session)
            # Drive.__init__ requires a successful virtual board boot. Only the
            # first SIM round may stand without the previous complete IF-12 set.
            cut = (self.halt is not None or bool(self.support_failure)
                   or self.fault not in ("", "UNSUPPORTED_MOTION"))
            posture = None
            if not cut and not any(self.command):
                if self.seq > 1:
                    posture = PosturePermit(self.seq, Posture.HOLD, self.device_session)
                elif self.event is None and not self.fault and not self.row["terminal"]:
                    posture = PosturePermit(self.seq, Posture.SIM_BOOTSTRAP, self.device_session)
            try:
                self.session.cycle(window, feedback, seq=self.seq, receiver=self.receiver,
                                   command=self.command, scale=stride_scale, stopped=self.still, quiet=self.quiet,
                                   inhibited=cut, posture=posture, finished=self.finished,
                                   commit=self.commit, dispatch=self.send)
            finally:
                self.evidence.update(self.session.receipt)
        except (ValueError, KeyError, TypeError, OverflowError, AttributeError, IndexError) as exc:
            # Only a verified pre-dispatch veto can surrender to local support.
            # The MCU does not consume the refused target or any host pose.
            self.session.revoke()
            self.command, self.event, self.quiet = ZERO, self.now, 0
            self.evidence["refusal"] = str(exc)
            if isinstance(exc, _BoardStopped):
                # Never convert an earlier MCU stop into a new host CUT.
                self.fault = str(exc)
                self.halt = dict(self.call("evidence", self.now), reason=self.fault, us=self.now)
                return
            self.fault = "POLICY_REFUSED"
            veto = (isinstance(exc, PreDispatchVeto) and self.evidence.get("veto", {}).get("reason") == str(exc)
                    and "grant_seq" not in self.evidence and "commit_ns" not in self.evidence)
            if veto:
                self.final_veto_reason = str(exc)
            if self.monitored and self.seq > 1 and veto:
                result = self.call("host_stop", self.now, self.seq-1)
                require(result["stop"], "MCU did not retire walking")
                self.halt = dict(result, reason=self.fault, us=self.now)
                if (result["ok"] and result["stop"] == 14 and result["local_active"] and not result["inhibited"]
                        and result["accepted"] == result["confirmed"] == self.seq-1):
                    self._veto = self.event, self.seq-1, self.now
                return
            self.halt = emergency(self.world, self.call, self.now, self.fault,
                                  self.call("cut", self.now), False)

    def service_halt(self, now):
        super().service_halt(now)
        if "local_active" not in self.halt:
            return
        # Drive the virtual peripherals only. C owns all decisions and GO
        # bytes. Never consult the SIM observer to select or resume an output.
        end = now
        status = self.call("evidence", end)
        if status["local_active"]:
            end, _ = exchange(self.world, self.call, now+250, local=True)
            status = self.call("evidence", end)
        if not (status["local_active"] or status["inhibited"] or status["brake_sent"]):
            end = brake_sweep(self.world, self.call, end+250)
            status = self.call("evidence", end)
        if self._veto is not None:
            event, previous, expected = self._veto
            elapsed = now+PERIOD-event
            # A missing round or secondary fault permanently invalidates this
            # handover. Never let a later quiet sample erase that history.
            if now != expected or not _local_round(status, previous, elapsed//PERIOD):
                self._veto = None
            elif elapsed >= 5_000_000:
                # The exchange finished early in this tick. Recheck the board
                # at the SIM scoring boundary, including power and interlocks.
                status = self.call("evidence", now+PERIOD)
                if not _local_round(status, previous, elapsed//PERIOD) or status["motion_state"] != 2:
                    self._veto = None
            if self._veto is not None:
                self._veto = event, previous, now+PERIOD
        self.halt.update(status)

    def final_veto_stop_confirmed(self):
        """SIM termination only. No rearm, healthy stop, or claim of hardware support."""
        if (not self.monitored or not self.halt or self.event is None or not self.final_veto_reason
                or self._veto != (self.event, self.seq-1, self.now)
                or self.fault != "POLICY_REFUSED" or self.command != ZERO or self.support_failure
                or self.last_grid != self.now or self.last_sample != self.now or self.hold_timed_out
                or self.now-self.event < 5_000_000 or (self.now-self.event) % PERIOD
                or not self.session.control or self.session.control.session.bound
                or self.session.control.pending is not None):
            return False
        return (_local_round(self.halt, self.seq-1, (self.now-self.event)//PERIOD)
                and self.halt["motion_state"] == 2 and self.stop_observation()["state"] == "SUPPORTED")

    def _observe(self, samples):
        super()._observe(samples)
        if (self.halt and self.halt["stop"] == 14 and self.now-self.event >= 5_000_000
                and self.quiet < 401):
            self.hold_timed_out = True

    def stop_observation(self):
        observation = super().stop_observation()
        if observation and self.halt["stop"] == 14 and observation["state"] == "SUPPORTED":
            if self.now-self.event < 5_000_000:
                observation["state"] = "PENDING"
            elif self.hold_timed_out:
                observation["state"] = "TIMEOUT"
        return observation
