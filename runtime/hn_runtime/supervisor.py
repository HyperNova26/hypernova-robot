# SPDX-License-Identifier: Apache-2.0
"""One HYPER host control cycle. Only a synchronous receiver commit can admit motion."""
from dataclasses import dataclass
from enum import Enum, auto
import hashlib
import math
from typing import Callable

import numpy as np

from hn_patrol.control import STATE_VALID_MS, state_window
from hn_policy.patrol import PatrolPolicy, check, compatible_window, matched_permit
from hn_policy.session import InvalidTarget, NOMINAL, SLOTS, WatchdogExpired, checked_positions

from .feedback import DeviceFeedback, FeedbackSession
from .observation import ObservationSource


class Posture(Enum):
    SIM_BOOTSTRAP = auto()
    HOLD = auto()


@dataclass(frozen=True, slots=True)
class PosturePermit:
    """Local permission for exactly one IF-12 round. Never grants walking."""
    seq: int
    kind: Posture
    session: FeedbackSession


@dataclass(frozen=True, slots=True)
class ControlWindow:
    """Host clock, owner and original grant limits sampled before inference."""
    start_ns: int
    run_id: int | None
    generation: int
    intent_generation: int
    connected: bool
    canceling: bool
    deadline_ms: int
    manual: int
    manual_until_ms: int
    limit_ms: int
    source_ms: tuple
    lease: tuple
    authorized: tuple
    session: FeedbackSession


class PreDispatchVeto(ValueError):
    """A policy or watchdog rejection before attempting any device dispatch."""


class FinalVeto(PreDispatchVeto):
    """A prepared walk was refused at the receiver before dispatch started."""


class _Stance:
    """Bootstrap and return to nominal over ten ticks using only accepted positions."""
    def __init__(self):
        self.last = np.array(NOMINAL)
        self.filtered = np.zeros(len(SLOTS))
        self.anchor = None
        self.idle = 0

    def accepted_walk(self, position):
        self.anchor = np.array(position)
        self.filtered.fill(0.)
        self.idle = 0

    def position(self, feedback):
        if feedback is not None:
            target = np.array(NOMINAL)
            if self.anchor is not None:
                self.idle += 1
                target += .5 * (1. + math.cos(math.pi * min(1., self.idle/10.))) * (self.anchor-target)
            self.filtered = .5*self.filtered + .5*np.asarray(feedback.dq, float)
            rate = np.where(np.abs(self.filtered) > .055, self.filtered, 0.)
            self.last = target - (.02 if self.anchor is None else .04)*np.clip(rate, -1., 1.)
        return checked_positions(self.last, list(range(len(SLOTS))))


def _digest(state):
    h = hashlib.sha256()
    for key in sorted(state):
        h.update(key.encode("ascii"))
        h.update(np.asarray(state[key], dtype="<f8").tobytes())
    return h.hexdigest()


class Supervisor:
    def __init__(self, source: ObservationSource, factory: Callable, *, session: FeedbackSession):
        # The local boot owner supplies this once, never a received command.
        check(isinstance(session, FeedbackSession), "DEVICE_SESSION")
        self._session = session
        self.source = source
        self.factory = factory
        self.control = self.actor = self.previous_ns = None
        self.scan_ms = self.scan_host_ms = None
        self.rest = _Stance()
        self.walked = False
        self._last_seq = 0
        self._hold_only = self._retired = False
        self.receipt = {}

    def revoke(self):
        self.source.invalidate()
        if self.control:
            self.control.revoke()

    def needs_feedback_round(self, generation):
        """A new owner needs a completed sample strictly after installation.

        This is a hold request only. It never grants motion or changes an
        observation timestamp. The normal checks in _walk still apply.
        """
        c = self.control
        return (c is not None and c.session.bound and generation == c.session.generation
                and self.previous_ns is not None
                and self.previous_ns // 1_000_000 <= c.ready_ns // 1_000_000)

    def request_hold(self):
        self._hold_only = True
        self.revoke()

    def cycle(self, window: ControlWindow, feedback: DeviceFeedback | None, *, seq, receiver,
              command, scale, stopped, quiet, inhibited, finished, commit, dispatch, posture=None):
        """Dispatch at most once. Receipts describe a result and never authorize it."""
        self.receipt = {}
        try:
            check(inhibited is False and not self._retired, "INHIBITED")
            check(window.session == self._session, "DEVICE_SESSION")
            check(type(seq) is int and seq == self._last_seq + 1 <= 0xffffffff, "ROUND")
            if seq > 1:
                check(isinstance(feedback, DeviceFeedback) and feedback.session == self._session,
                      "FEEDBACK_SESSION")
            self._last_seq = seq
            check(len(command) == 3 and all(math.isfinite(v) for v in command), "TWIST")
            moving = any(command)
            if moving:
                check(not self._hold_only and posture is None and seq > 1, "WALK_INHIBITED")
            else:
                kind = Posture.SIM_BOOTSTRAP if seq == 1 else Posture.HOLD
                check(isinstance(posture, PosturePermit) and type(posture.seq) is int
                      and posture.seq == seq and posture.kind is kind
                      and posture.session == self._session, "POSTURE_DENIED")
                if seq == 1:
                    check(feedback is None and not self._hold_only, "BOOTSTRAP")
                else:
                    self.source.check_feedback(feedback, seq)
            self._prepare(window, receiver, moving, stopped, quiet, finished)
            if moving:
                self._walk(window, receiver, command, scale, feedback, seq, commit, dispatch)
            else:
                dispatch(40, self.rest.position(feedback))
            self.previous_ns = window.start_ns
        except Exception:
            # A rejected or partially dispatched round cannot be retried in this boot.
            self._retired = True
            self.revoke()
            raise

    def _prepare(self, w, sample, moving, stopped, quiet, finished):
        if not moving and (self._hold_only or not w.connected or w.canceling):
            self.revoke()
            self.walked = False
            return
        if sample is None:
            check(not self.control and not moving, "NO_RECEIVER")
            return
        if self.control is None:
            self.control = PatrolPolicy(w.run_id)
        c = self.control
        s = c.session
        gen = w.generation
        check(s.run_id == w.run_id == sample["run_id"] and
              gen == sample["generation"] and gen >= s.generation, "OWNER")
        if self.walked and not moving:
            self.revoke()
            self.walked = False
        try:
            c.advance(w.start_ns)
        except WatchdogExpired as exc:
            # The previous proposal's observation can expire even when this
            # tick has a fresh velocity grant. Never renew that old owner.
            self.receipt["veto"] = dict(reason=str(exc), stage="watchdog")
            raise PreDispatchVeto(str(exc)) from exc
        if gen > s.generation and not moving:
            if s.bound:
                self.revoke()
                return
            if (not stopped or gen != w.intent_generation or
                    sample["retired"] or sample["mode"] not in (1, 2)):
                return
            check(quiet >= 401 and self.previous_ns is not None, "STOP_UNCONFIRMED")
            check(not sample["velocity"] or not any(sample["velocity"]), "MOVING_INSTALL")
            self.source.reset()
            try:
                self.actor = self.factory(sample["mode"])
            except Exception as exc:
                raise ValueError("POLICY_UNAVAILABLE") from exc
            self.name = getattr(self.actor, "name", type(self.actor).__name__)
            c.install(self.actor, gen, sample["mode"], sample["seq"], stopped=stopped,
                      assessed_ms=self.previous_ns // 1_000_000, finished=finished)
            self.receipt.update(installed_ns=c.ready_ns, stop_samples=quiet, mode=c.mode,
                            actor=self.name, generation=gen)
        elif s.bound and sample["retired"]:
            self.revoke()

    def _walk(self, w, sample, command, scale, feedback, axis_seq, commit, dispatch):
        c = self.control
        mode = 2 if w.manual else 1
        owner = w.manual or w.intent_generation
        check(c and c.session.bound and mode == c.mode and owner == w.generation == w.intent_generation
              and w.connected and not w.canceling, "OWNER")
        check(w.lease[0] <= w.start_ns/1.e6 and w.limit_ms <= w.deadline_ms
              and (not w.manual or w.limit_ms <= w.manual_until_ms), "DEADLINE")
        grant = matched_permit(sample, w.lease, command, scale)
        check(w.authorized == tuple(map(float, np.asarray(sample["velocity"], np.float32))), "TWIST")
        state = self.source.observe(feedback, axis_seq)
        stamps = self.source.stamps
        if self.scan_ms != stamps["scan_ms"]:
            self.scan_ms, self.scan_host_ms = stamps["scan_ms"], w.start_ns // 1_000_000
        # Keep host lower bounds separate from the original sensor clocks.
        observed = min(self.previous_ns // 1_000_000, self.scan_host_ms)
        self.receipt.update(actor=self.name, generation=grant.generation, mode=grant.mode,
                        observed_ms=observed, stamps=stamps, observation_sha256=_digest(state))
        try:
            proposal = c.propose(grant, state, observed)
        except InvalidTarget as exc:
            # No lease commit or IF-12 dispatch has been attempted. A monitored
            # MCU may retire this owner and hold its own last confirmed pose.
            self.receipt["veto"] = dict(reason=str(exc), stage="target")
            raise PreDispatchVeto(str(exc)) from exc
        active, started, sent = True, False, False
        attempt = None

        def send(ns, seq, expires, velocity):
            nonlocal active, started, sent, attempt
            check(active, "COMMIT_CLOSED")
            active = False
            attempt = ns, seq, expires
            check(state_window(w.source_ms, ns), "STALE_SOURCE")
            limit = min(w.limit_ms, min(w.source_ms) + STATE_VALID_MS)
            ttl = min(compatible_window(sample, seq, velocity), c.consume(proposal, ns, seq, expires, limit))
            started = True
            dispatch(ttl, proposal.position)
            sent = True
            self.receipt.update(commit_ns=ns, final_seq=seq, final_expires_ms=expires,
                            final_velocity=list(velocity), grant_seq=grant.seq, if12_seq=axis_seq)

        # The receiver holds its revocation lock throughout send, including dispatch.
        try:
            commit(sample, send)
        except ValueError as exc:
            if not started and str(exc) in ("REVOKED", "EXPIRED", "SHORT_LEASE", "STALE_SOURCE"):
                # Record the actual receiver clock only if it called send. A
                # refusal has no commit timestamp, grant or IF-12 command.
                if attempt is not None:
                    attempt = dict(ns=attempt[0], seq=attempt[1], expires_ms=attempt[2])
                self.receipt["veto"] = dict(reason=str(exc), attempt=attempt,
                                            observation_deadline_ms=c.observation_deadline)
                raise FinalVeto(str(exc)) from exc
            if isinstance(exc, PreDispatchVeto):
                # A transport exception cannot establish a pre-dispatch veto.
                raise ValueError("DISPATCH_UNCERTAIN") from exc
            raise
        finally:
            active = False
        check(sent and c.pending is None, "NOT_SENT")
        self.rest.accepted_walk(proposal.position)
        self.walked = True
