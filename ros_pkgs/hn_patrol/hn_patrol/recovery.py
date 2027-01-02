# SPDX-License-Identifier: Apache-2.0
"""Independent position evidence for a stopped SIM patrol. No motion commands."""
import math
import secrets
import time

from .absolute_fix import solve
from .corridor import DrawnPatrol
from .corridor_geometry import near
from .localization import PositionTracker
from .obstacle import SCAN_TTL_NS
from .patrol_scan import detour
from .queue import require


TTL = SCAN_TTL_NS / 1e9


def _agree(a, b):
    return (math.dist(a[:2], b[:2]) <= .04
            and abs(math.remainder(a[2]-b[2], math.tau)) <= .03)


class PositionEvidence:
    """Ephemeral by design. A prior run, owner, loss or sensor epoch cannot establish a fix."""

    def __init__(self, campus, anchors):
        self.campus = campus
        self.anchors = dict(anchors)
        self.last_stamp = -1.
        self.drop("WAIT_FOR_SAFE_STOP")

    def drop(self, reason):
        self.reason = reason
        self.pose = self.token = self.scope = None
        self.samples = self.matches = 0
        self.received = self.captured = self.installed = None

    def current(self, scope, now):
        return (self.scope == scope and self.token and 0 <= now-self.captured < TTL
                and 0 <= time.monotonic()-self.received < TTL)

    def observe(self, estimator, scope, now, stamp, observations, scan):
        """Use the exact frame observed by Perception, never a restamped prior."""
        received = time.monotonic()
        if (type(stamp) not in (int, float) or not self.last_stamp < stamp == estimator.last_scan
                or not estimator.guard.status(stamp)["ready"]):
            self.drop("SCAN_STALE")
            return
        if (scope != self.scope or stamp-self.last_stamp >= TTL or self.samples and
                (not 0 <= now-self.captured < TTL or not 0 <= received-self.received < TTL)):
            self.drop("POSITION_UNCONFIRMED")
        self.last_stamp = stamp
        try:
            candidate = solve(self.campus, self.anchors, observations, scan, stamp)
        except ValueError as exc:
            self.drop(str(exc))
            return
        pose = candidate.pose.tolist()
        # An anchor solution and near scan alone cannot restore the independent
        # position stream. Validate the original, synchronous sample against
        # the survey, without feeding it back into the lost tracker.
        tracker = PositionTracker(self.campus, pose)
        tracker.time = stamp
        tracker.receive(stamp, estimator.position)
        if tracker.mode != "TRACKING":
            self.drop("INDEPENDENT_POSITION_REQUIRED")
            return
        if not _agree(pose, tracker.pose) or (self.pose and not _agree(self.pose, pose)):
            self.drop("POSITION_DISAGREEMENT")
            return
        self.scope, self.captured, self.received = scope, now, received
        self.samples += 1
        self.matches = candidate.matches
        if not self.pose:
            self.pose = pose
        if self.samples == 3:
            # Preserve the actual obstacle guard, its latches and its clock.
            estimator.localizer = tracker
            self.installed = now
        if self.samples == 5:
            # Two later frames give M1 time to observe the corrected pose.
            self.token = secrets.token_hex(16)
            self.reason = ""


class RecoveryPatrol(DrawnPatrol):
    """Keep the mission HELD through both independent fixes and M1 re-evaluation."""

    def __init__(self, db_path, campus, *, anchors, **kwargs):
        self.position = PositionEvidence(campus, anchors)
        super().__init__(db_path, campus, plan_detour=detour, **kwargs)
        if self.state.get("lost"):
            with self.transaction():
                self.state.pop("confirmed_position", None)
                self._invalidate("RELOCALIZED")

    def relocalize(self, captured_at, ranges):
        raise ValueError("INDEPENDENT_POSITION_REQUIRED")

    def scope(self):
        s = self.state
        return (s["run_id"], s["attempt"], s["idx"], self.map.version, s.get("lost_at"), s.get("selected_token"))

    def position_current(self):
        s = self.state
        return bool(s.get("lost") and s["run_id"] and s["phase"] == s["queue_state"] == "HELD"
                    and not (s["charge_id"] or s["early"] or s["goal"] or s.get("cancel_reason"))
                    and self.position.current(self.scope(), self.clock()))

    def _recoverable(self):
        s, proof = self.state, self.position
        if not s.get("lost"):
            return True
        return (self.position_current() and proof.token == s.get("confirmed_position")
                and self._observed_at > proof.installed and near(proof.pose, self.obs)
                and not any(self.obs.command))

    def abandon_fix(self, reason):
        self.position.drop(reason)
        s = self.state
        if s.get("lost") and (s.get("confirmed_position") or s.get("detour")):
            with self.transaction():
                s.pop("confirmed_position", None)
                self._invalidate("RELOCALIZED")
                self._hold("LOCALIZATION_LOST")
                self.event("POSITION_INVALIDATED", reason=reason)

    def _cancel(self, reason):
        if self.state.get("lost"):
            self.position.drop(reason)
            self.state.pop("confirmed_position", None)
            self._invalidate(None)
        super()._cancel(reason)

    def _control(self, action, args):
        s = self.state
        if action == "confirm_position":
            proof = self.position
            require(self.position_current() and args.get("token") == proof.token and not s.get("confirmed_position"),
                    "POSITION_CHANGED")
            self._check_route()
            s["confirmed_position"] = proof.token
            self.changed()
            self.event("POSITION_CONFIRMED", token=proof.token, pose=proof.pose, samples=proof.samples,
                       matches=proof.matches, map_version=self.map.version, scan_s=proof.last_stamp,
                       attempt=s["attempt"], index=s["idx"])
            return
        if s.get("lost") and action in ("resume", "return"):
            require(action == "resume" and s.get("detour") and self.position_current(), "LOCALIZATION_LOST")
        super()._control(action, args)
        if action == "resume":
            s.pop("confirmed_position", None)

    def _advance(self):
        s, o = self.state, self.obs
        # M1 can still report loss after the navigation source has cleared.
        # Its subsequent HELD is expected until the explicit M1 review.
        if s.get("lost") and (self.position.token or s.get("confirmed_position")):
            if "LOCALIZATION_LOST" in (o.nav_fault, o.fault):
                self.position.drop("LOCALIZATION_LOST")
            elif self.position.token and not self.position_current():
                self.position.drop("POSITION_UNCONFIRMED")
            if s.get("confirmed_position") and s["confirmed_position"] != self.position.token:
                # A rejected or expired frame must not leave a durable approval
                # that blocks confirmation of the next independent observation.
                s.pop("confirmed_position")
                self._invalidate("RELOCALIZED")
                self._hold("LOCALIZATION_LOST")
                self.event("POSITION_INVALIDATED", reason=self.position.reason or "POSITION_CHANGED")
        super()._advance()
