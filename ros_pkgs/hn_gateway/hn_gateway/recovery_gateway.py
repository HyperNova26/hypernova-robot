# SPDX-License-Identifier: Apache-2.0
"""SIM-only two-step approval of a fresh pose, then a separately checked path."""
from hn_patrol.corridor import near

from .gateway import check
from .patrol_gateway import PatrolGateway


class RecoveryGateway(PatrolGateway):
    def _connection(self, connected):
        if not connected:
            self.patrol.abandon_fix("DISCONNECTED")
        super()._connection(connected)

    def _stopped(self):
        p, w, d = self.patrol, self.sim, self.driver
        s = p.state
        return (self.token and self.clock() < self.lease and s["phase"] == s["queue_state"] == "HELD"
                and not (p.storage_fault or s["charge_id"] or s.get("handoff") or s["early"] or s.get("cancel_reason")
                         or s["goal"] or w.charging or w.docked or w.drive.fault or w.drive.event is not None
                         or d.assessment.estop_latched or d.motion.mode or self._manual.generation)
                and d.station_available and w.campus_monitor.status()["ready"] and w.sensor_stop_confirmed())

    def _candidate(self):
        p = self.patrol
        return (p.position_current() and self._stopped() and self._status()["ready"]
                and near(p.position.pose, self._observation(True)))

    def tick(self, dt):
        super().tick(dt)
        p, w = self.patrol, self.sim
        proof, s, rig = p.position, p.state, w.sensors
        if not s.get("lost"):
            proof.drop("WAIT_FOR_SAFE_STOP")
            return
        if not self._stopped():
            return p.abandon_fix("WAIT_FOR_SAFE_STOP")
        if rig.scan is not None:
            proof.observe(rig.estimator, p.scope(), p.clock(), w.steps/50, rig.landmarks, rig.scan)
        if proof.token and not p.position_current():
            return p.abandon_fix("SCAN_STALE")
        if s.get("confirmed_position"):
            if proof.token != s["confirmed_position"] or not self._candidate():
                return p.abandon_fix(proof.reason or "POSITION_CHANGED")
            if not self.driver.assessment.eligible and self.clock()-self.requested_at >= 1.:
                p.abandon_fix("GUARD_HELD")

    def _command(self, request_id, action, params):
        p, d = self.patrol, self.driver
        s = p.state
        if s.get("lost") and action in ("arm", "resume", "return"):
            check(action == "resume" and self._candidate() and s.get("detour")
                  and d.assessment.eligible, "LOCALIZATION_LOST")
        if action != "confirm_position":
            return super()._command(request_id, action, params)
        check(self._candidate(), "POSITION_CHANGED")
        before = s["queue_version"]
        result = super()._command(request_id, action, params)
        if s["queue_version"] != before and s.get("confirmed_position") == p.position.token:
            self.requested_at = self.clock()
            if not d.assessment.eligible:
                try:
                    self.sim.sensors.review_socket.send(f"CHECK {d.assessment.assessed_steady_ms}".encode("ascii"))
                except OSError:
                    p.abandon_fix("GUARD_UNAVAILABLE")
                    raise ValueError("GUARD_UNAVAILABLE") from None
        return result

    def snapshot(self):
        state = super().snapshot()
        p = self.patrol
        if p.state.get("lost"):
            proof = p.position
            current = self._candidate()
            stage = "SEARCHING"
            if current:
                stage = "CONFIRM"
                if p.state.get("confirmed_position"):
                    stage = "REVIEW" if state["detour"] and state["nav2"]["ready"] else "GUARD"
            reason = proof.reason
            if stage == "GUARD" and state["reason"] == "INTERVENTION":
                stage = reason = "INTERVENTION"
            state["recovery"] = dict(stage=stage, reason=reason, matches=proof.matches,
                                     token=proof.token if stage == "CONFIRM" else None,
                                     pose=proof.pose if current else None, samples=proof.samples,
                                     run_id=p.state["run_id"])
        return state
