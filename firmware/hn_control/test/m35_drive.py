# SPDX-License-Identifier: Apache-2.0
"""Connect the HYPER supervisor to the simulated R7, free body and recorded clocks."""
import time

import numpy as np

from hn_policy.session import KD, KP, SLOTS
from hn_runtime.supervisor import ControlWindow, FinalVeto, Posture, PosturePermit, Supervisor
from m23_loop import brake_sweep, emergency, exchange
from m23_world import require
from m26_loop import Drive, ZERO
from m32_gait import SteeringTrot
from m33_gait import OmniTrot
from m35_observation import JOINTS, Observations
from m38_feedback import R7, decode_feedback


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


def control_window(row, run_id):
    """Translate the recorded host boundary. A pre-start tick has no intent."""
    intent = row["intent"] or {}
    return ControlWindow(start_ns=row["window_ns"], run_id=run_id, generation=row["generation"],
                         intent_generation=intent.get("generation", 0), connected=intent.get("connected", False),
                         canceling=intent.get("canceling", True), deadline_ms=intent.get("deadline_ms", 0),
                         manual=row["manual"], manual_until_ms=row["manual_until_ms"],
                         limit_ms=row["limit_ms"], source_ms=tuple(row["source_ms"]),
                         lease=tuple(row["lease"]), authorized=tuple(row["authorized"]), session=R7)


class _BoardStopped(ValueError):
    """The MCU had already retired motion before this admission."""


class PolicyDrive(Drive):
    """A recorded host window and a separate MCU clock, joined only by remaining TTL."""
    def _controller(self, root, policy):
        return Supervisor(Observations(root, self.world), patrol_actor if policy is None else policy, session=R7)

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.allow_turn = self.allow_lateral = True
        self.monitored = False
        self.hold_timed_out = False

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
            feedback = decode_feedback(self.report, self.seq, self.now) if self.seq > 1 else None
            if isinstance(self.session.actor, Fixture):
                self.session.actor.scale = stride_scale
            window = control_window(self.row, self.run_id)
            # Drive.__init__ requires a successful virtual board boot. Only the
            # first SIM round may stand without the previous complete IF-12 set.
            cut = (self.halt is not None or bool(self.support_failure)
                   or self.fault not in ("", "UNSUPPORTED_MOTION"))
            posture = None
            if not cut and not any(self.command):
                if self.seq > 1:
                    posture = PosturePermit(self.seq, Posture.HOLD, R7)
                elif self.event is None and not self.fault and not self.row["terminal"]:
                    posture = PosturePermit(self.seq, Posture.SIM_BOOTSTRAP, R7)
            try:
                self.session.cycle(window, feedback, seq=self.seq, receiver=self.receiver,
                                   command=self.command, scale=stride_scale, stopped=self.still, quiet=self.quiet,
                                   inhibited=cut, posture=posture, finished=self.finished,
                                   commit=self.commit, dispatch=self.send)
            finally:
                self.evidence.update(self.session.receipt)
        except (ValueError, KeyError, TypeError, OverflowError, AttributeError, IndexError) as exc:
            # Only a final veto of a prepared proposal may surrender control.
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
            if self.monitored and self.seq > 1 and isinstance(exc, FinalVeto):
                result = self.call("host_stop", self.now, self.seq-1)
                require(result["stop"], "MCU did not retire walking")
                self.halt = dict(result, reason=self.fault, us=self.now)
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
        self.halt.update(status)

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
