# SPDX-License-Identifier: Apache-2.0
"""M35 SIM-only policy supervisor for the M26 R7 free body and four motor buses."""
import hashlib
import time

import numpy as np

from hn_patrol.control import STATE_VALID_MS, state_window
from hn_policy.patrol import PatrolPolicy, check, compatible_window, matched_permit
from hn_policy.session import KD, KP, SLOTS, _positions
from m23_loop import brake_sweep, emergency, exchange
from m23_world import require
from m26_loop import Drive, StraightTrot, ZERO
from m32_gait import SteeringTrot
from m33_gait import OmniTrot
from m35_observation import JOINTS, Observations
from m38_feedback import decode_feedback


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


def digest(state):
    h = hashlib.sha256()
    for key in sorted(state):
        h.update(key.encode("ascii"))
        h.update(np.asarray(state[key], dtype="<f8").tobytes())
    return h.hexdigest()


class Supervisor:
    def __init__(self, root, world, factory):
        self.source = Observations(root, world)
        self.factory = factory
        self.control = self.actor = self.previous_ns = None
        self.scan_ms = self.scan_host_ms = None
        self.rest = StraightTrot()
        self.rest.reset()
        self.walked = False

    def revoke(self):
        if self.control:
            self.control.revoke()

    def request_hold(self):
        self.revoke()

    def stand(self, report, seq, now):
        # No plugin may choose the bootstrap target, run during a pause, or
        # extend its lifetime with a zero command. Blend only the last accepted
        # position toward neutral using the existing M26 10-tick stop law.
        state = dict(command=ZERO)
        if seq > 1:
            state["dq"] = np.asarray(decode_feedback(report, seq, now).dq, float)
        return _positions(self.rest.act(state), list(range(12)))

    def prepare(self, drive):
        r, evidence = drive.row, drive.evidence
        sample, start = evidence["receiver"], r["window_ns"]
        if sample is None:
            check(not self.control and not any(drive.command), "NO_RECEIVER")
            return
        if self.control is None:
            self.control = PatrolPolicy(evidence["run_id"])
        c = self.control
        s = c.session
        gen = r["generation"]
        check(s.run_id == evidence["run_id"] == sample["run_id"] and
              gen == sample["generation"] and gen >= s.generation, "OWNER")
        if self.walked and not any(drive.command):
            self.revoke()
            self.walked = False
        c.advance(start)
        if gen > s.generation and not any(drive.command) and not drive.event and not drive.fault:
            if s.bound:
                self.revoke()
                return
            if (not drive.still or gen != r["intent"]["generation"] or
                    sample["retired"] or sample["mode"] not in (1, 2)):
                return
            check(not sample["velocity"] or not any(sample["velocity"]), "MOVING_INSTALL")
            self.source.reset()
            try:
                self.actor = self.factory(sample["mode"])
            except Exception as exc:
                raise ValueError("POLICY_UNAVAILABLE") from exc
            self.name = getattr(self.actor, "name", type(self.actor).__name__)
            c.install(self.actor, gen, sample["mode"], sample["seq"], stopped=drive.still,
                      assessed_ms=self.previous_ns // 1_000_000, finished=drive.finished)
            evidence.update(installed_ns=c.ready_ns, stop_samples=drive.quiet, mode=c.mode,
                            actor=self.name, generation=gen)
        elif s.bound and sample["retired"]:
            self.revoke()

    def walk(self, drive, scale):
        r, evidence = drive.row, drive.evidence
        sample, c = evidence["receiver"], self.control
        mode = 2 if r["manual"] else 1
        owner = r["manual"] or r["intent"]["generation"]
        check(c and c.session.bound and mode == c.mode and owner == r["generation"] == r["intent"]["generation"]
              and r["intent"]["connected"] and not r["intent"]["canceling"], "OWNER")
        check(r["lease"][0] <= r["window_ns"]/1.e6 and r["limit_ms"] <= r["intent"]["deadline_ms"]
              and (not r["manual"] or r["limit_ms"] <= r["manual_until_ms"]), "DEADLINE")
        grant = matched_permit(sample, r["lease"], drive.command, scale)
        check(r["authorized"] == list(map(float, np.asarray(sample["velocity"], np.float32))), "TWIST")
        state = self.source.sample(drive.report, drive.seq)
        stamps = self.source.stamps
        if self.scan_ms != stamps["scan_ms"]:
            self.scan_ms, self.scan_host_ms = stamps["scan_ms"], r["window_ns"] // 1_000_000
        # Report arrives during the preceding interval. Use its start as a
        # conservative host lower bound. Preserve the original SIM timestamps.
        observed = min(self.previous_ns // 1_000_000, self.scan_host_ms)
        evidence.update(actor=self.name, generation=grant.generation, mode=grant.mode,
                        observed_ms=observed, stamps=stamps, observation_sha256=digest(state))
        if isinstance(self.actor, Fixture):
            self.actor.scale = scale
        proposal = c.propose(grant, state, observed)

        def send(ns, seq, expires, velocity):
            check(state_window(r["source_ms"], ns), "STALE_SOURCE")
            limit = min(r["limit_ms"], min(r["source_ms"]) + STATE_VALID_MS)
            ttl = min(compatible_window(sample, seq, velocity), c.consume(proposal, ns, seq, expires, limit))
            evidence.update(commit_ns=ns, final_seq=seq, final_expires_ms=expires,
                            final_velocity=list(velocity), grant_seq=grant.seq, if12_seq=drive.seq)
            drive.send(ttl, proposal.position)

        drive.awaiting_commit = True
        drive.commit(sample, send)
        drive.awaiting_commit = False
        check(c.pending is None and "commit_ns" in evidence, "NOT_SENT")
        self.rest.last = np.array(proposal.position)
        self.rest.steps = 1
        self.walked = True


class _BoardStopped(ValueError):
    """The MCU had already retired motion before this admission."""


class PolicyDrive(Drive):
    """A recorded host window and a separate MCU clock, joined only by remaining TTL."""
    def _controller(self, root, policy):
        return Supervisor(root, self.world, patrol_actor if policy is None else policy)

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.allow_turn = self.allow_lateral = True
        self.monitored = False
        self.hold_timed_out = False

    def monitor_supply(self):
        """Enable an independent simulated rail sampler before any motion."""
        require(not self.seq and not self.monitored and self.call("supply", self.now)["ok"],
                "invalid supply setup")
        self.monitored = True

    def cycle(self, row, command, scale, *, run_id, receiver, commit, finished=time.monotonic_ns):
        self.row, self.commit, self.finished = row, commit, finished
        self.evidence = dict(run_id=run_id, receiver=receiver)
        self.step(tuple(command), row["generation"], row["terminal"], row["ttl_ms"], scale,
                  manual=bool(row["manual"]))
        self.session.previous_ns = row["window_ns"]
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
        self.awaiting_commit = False
        try:
            self.session.prepare(self)
            if any(self.command):
                self.session.walk(self, stride_scale)
            else:
                self.send(40, self.session.stand(self.report, self.seq, self.now))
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
            if (self.monitored and self.awaiting_commit and "commit_ns" not in self.evidence
                    and str(exc) in ("REVOKED", "EXPIRED", "SHORT_LEASE", "STALE_SOURCE")):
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
