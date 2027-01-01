# SPDX-License-Identifier: Apache-2.0
"""Local, simulation-only manual charging. No charger or motion transport."""
from dataclasses import dataclass
import math
import secrets
import time

from .energy import RESERVE
from .engine import Observation, Patrol, STOP_FRESH_S, join, length
from .queue import decode_route, require
from .store import encode


def check_field(anchor, note, boot):
    require(isinstance(note, dict) and note.get("source") == "MOCK_FIELD_LOG", "FIELD_RECORD_REQUIRED")
    require(all(encode(note.get(k)) == encode(anchor[k]) for k in ("attendant", "run_id", "charge_id", "pack")),
            "FIELD_IDENTITY")
    require(note.get("supervised") is True, "SUPERVISION_REQUIRED")
    times = [anchor["at"]] + [note.get(k) for k in (
        "seated", "drive_isolated", "logic_off", "manual_permission", "started", "ended",
        "current_checked", "permission_revoked", "detached")] + [boot]
    require(all(type(t) in (int, float) and math.isfinite(t) for t in times) and
            all(a < b for a, b in zip(times, times[1:])), "FIELD_SEQUENCE")
    current = note.get("current_a")
    require(type(current) in (int, float) and current == 0., "CURRENT_NOT_ZERO")


@dataclass(frozen=True, kw_only=True)
class BootObservation(Observation):
    """The local SIM adapter supplies explicit feedback, independent of the field log."""
    captured_at: float
    robot: str
    board: str
    mcu_boot: int
    power_checked: bool
    estop: bool
    location_valid: bool
    guard_idle: bool
    docked: bool | None = None
    charging: bool | None = None
    soc: float | None = None
    pack: str = ""
    stopped: bool = False


STEPS = {
    "record_charge": ("FIELD_REQUIRED", "RECONCILED"),
    "approve_idle": ("RECONCILED", "ROBOT_IDLE"),
    "approve_queue": ("ROBOT_IDLE", "QUEUE_CONFIRMED"),
    "resume_attended": ("QUEUE_CONFIRMED", "RESUME_PENDING"),
}


class AttendedPatrol(Patrol):
    """Use the regular queue and route engine, with a separate durable charging profile."""

    def __init__(self, db_path, campus, mode="MOCK", *, mcu_boot, attendant="mock-field-01",
                 clock=time.time, **kwargs):
        require(type(mcu_boot) is int and 0 < mcu_boot < 2**32, "BOOT_ID_INVALID")
        require(isinstance(attendant, str) and 0 < len(attendant.strip()) <= 100, "ATTENDANT")
        self.mcu_boot, self.attendant = mcu_boot, attendant
        self._boot_at, self._session = clock(), secrets.token_hex(16)
        self._stamp = self._received = None
        super().__init__(db_path, campus, mode, clock=clock, **kwargs)

    def _restore(self, mode):
        # An ordinary auto-docking writer must not take over this database.
        super()._restore(mode + "-ATTENDED")
        self.control_version += "-attended"
        if h := self.state.get("handoff"):
            h["stage"] = "FIELD_REQUIRED" if self.state["charge_id"] else "RECONCILED"
            h.pop("operator", None)
            h.pop("blocked", None)
            super().changed()

    def _at_station(self):
        s, o = self.state, self.obs
        require(o.still and not any(o.command) and o.docked is False and o.charging is False,
                "WAIT_FOR_SAFE_STOP")
        route = self._check_route()
        h = dict(stage="POWER_CYCLE_REQUIRED", at=self.clock(), run_id=s["run_id"], item=s["item"],
                 charge_id=s["charge_id"], attendant=self.attendant, robot="HYPER-v1", board="L3-SIM",
                 mcu_boot=self.mcu_boot, pack=o.pack, soc=o.soc, xy=o.xy, stopped=o.still,
                 required_soc=s["required_soc"], idx=s["idx"], map_version=self.map.version,
                 revision=route["revision"], token=route["token"])
        s["handoff"] = h
        self._hold("FIELD_HANDOFF")
        self.event("FIELD_HANDOFF", **h)

    def changed(self):
        # Queue edits (including a due schedule) and a new hold revoke consent.
        if (h := self.state.get("handoff")) and "operator" in h:
            self.event("APPROVAL_REVOKED", stage=h["stage"], operator=h.pop("operator"))
            h["stage"] = "RECONCILED"
        super().changed()

    def _check_plan(self, h):
        s = self.state
        require(s["queue_state"] == "HELD" and not s["goal"] and
                all(s[k] == h[k] for k in ("run_id", "item", "idx", "pack")), "RUN_CHANGED")
        route = self._check_route()
        require(route["revision"] == h["revision"] and route["token"] == h["token"]
                and h["map_version"] == self.map.version, "PLAN_CHANGED")
        original = self.one("SELECT * FROM run_routes WHERE run_id=?", h["run_id"])
        require(original and self.one("""SELECT id FROM queue_items WHERE id=? AND run_id=?
                AND status='HELD' AND kind='PATROL'""", h["item"], h["run_id"]), "CHARGE_PARENT")
        decode_route(original, route["id"], self.map.version, h["token"])
        return route

    def _check_device(self, h):
        o = self.obs
        require(isinstance(o, BootObservation) and type(o.mcu_boot) is int and
                o.mcu_boot == self.mcu_boot != h["mcu_boot"], "BOOT_UNCONFIRMED")
        require(type(o.captured_at) in (float, int) and self._boot_at < o.captured_at <= self._observed_at
                and 0 <= self.clock() - o.captured_at < STOP_FRESH_S
                and 0 <= time.monotonic() - self._observed_steady < STOP_FRESH_S, "STALE_READING")
        require((o.robot, o.board, o.pack) == (h["robot"], h["board"], h["pack"]), "DEVICE_CHANGED")
        require(o.power_checked is True and o.estop is False and o.location_valid is True
                and o.guard_idle is True and o.connected is True and o.safe is True
                and not self.state.get("mock_estop_latched") and not o.block and o.obstacle is False
                and o.stopped is True and o.still and o.control == "IDLE" and o.command == (0., 0., 0.)
                and math.dist(o.xy, self.map.station) <= .2 and self.map.free(*o.xy), "DEVICE_UNCONFIRMED")
        require(o.docked is False and o.charging is False, "SEPARATION_CONFLICT")
        route = self._check_plan(h)
        total = sum(length(p["path"]) for p in route["segments"]) + length(route["access"])
        inspections = sum(p["inspect"] for p in route["segments"][h["idx"]:])
        need = self.energy.cost(total, inspections) + RESERVE
        # A separated, stationary robot can be taken out of service on a short charge.
        if not self.state.get("cancel_reason"):
            require(o.soc >= max(h["required_soc"], need), "CHARGE_SHORT")
        return route

    def ticket(self):
        """Local challenge bound to this startup, run, charge, stage and queue revision."""
        with self.lock:
            h = self.state.get("handoff")
            require(h and h["stage"] != "POWER_CYCLE_REQUIRED", "FIELD_REQUIRED")
            require(self._received is not None, "FRESH_READING_REQUIRED")
            self._check_device(h)
            return dict(session=self._session, run_id=h["run_id"], charge_id=h["charge_id"],
                        stage=h["stage"], version=self.state["queue_version"])

    def _record(self, h, note):
        check_field(h, note, self._boot_at)
        route = self._check_plan(h)
        cid = h["charge_id"]
        require(self.state["charge_id"] == cid, "CHARGE_ID")
        charge = self.db.execute("""UPDATE charges SET docked_at=?,started_at=?,ended_at=?,
            separated_at=?,final_soc=? WHERE item_id=? AND run_id=? AND pack=? AND started_at IS NULL
            AND ended_at IS NULL AND separated_at IS NULL AND required_soc=?""",
            (note["seated"], note["started"], note["ended"], note["detached"], self.obs.soc,
             cid, h["run_id"], h["pack"], h["required_soc"]))
        require(charge.rowcount == 1, "CHARGE_ID")
        cancel = self.state.get("cancel_reason")
        child = self.db.execute("""UPDATE queue_items SET status=?,reason=?
            WHERE id=? AND kind='CHARGE' AND parent_id=? AND run_id=? AND status='HELD'""",
            ("CANCELED" if cancel else "SUCCEEDED", cancel or "", cid, h["item"], h["run_id"]))
        require(child.rowcount == 1, "CHARGE_PARENT")
        prefix = join(*(s["path"] for s in route["segments"][:h["idx"]]))
        self.state.update(charge_id=None, access=[], return_path=[], depart_path=prefix)
        if not self.state.get("cancel_reason"):
            self._hold("RESUME_REQUIRED")
        self.event("FIELD_IMPORT", evidence=note, charge_id=cid)
        self.event("DEVICE_RECONCILED", source="SIM_DEVICE", charge_id=cid, reading=vars(self.obs))

    def _control(self, action, a):
        h = self.state.get("handoff")
        if not h or action in ("stop", "cancel"):
            return super()._control(action, a)
        if action == "pause":
            # A new pause can supersede approvals even if the visible reason was already PAUSED.
            version = self.state["queue_version"]
            super()._control(action, a)
            if version == self.state["queue_version"]:
                self.changed()
            return
        require(action in STEPS, "FIELD_REQUIRED")
        before, after = STEPS[action]
        require(h["stage"] == before, "APPROVAL_ORDER")
        require(encode(a.get("ticket")) == encode(self.ticket()), "TICKET_CHANGED")
        if action == "record_charge":
            self._record(h, a.get("note"))
        else:
            require(not self.state.get("cancel_reason"), "STOPPING")
            operator = a.get("operator")
            require(isinstance(operator, str) and 0 < len(operator.strip()) <= 100
                    and operator == h.get("operator", operator), "OPERATOR_CHANGED")
            h["operator"] = operator
        h["stage"] = after
        super().changed()
        self.event("HANDOFF_STAGE", stage=after, charge_id=h["charge_id"], operator=h.get("operator"),
                   captured_at=self.obs.captured_at, mcu_boot=self.mcu_boot)

    def _advance(self):
        s = self.state
        h = s.get("handoff")
        if not h:
            o = self.obs
            if isinstance(o, BootObservation) and (
                    type(o.mcu_boot) is not int or o.mcu_boot != self.mcu_boot
                    or o.estop is not False or o.power_checked is not True or o.location_valid is not True):
                return self._hold("DEVICE_UNCONFIRMED")
            return super()._advance()
        if h["stage"] == "POWER_CYCLE_REQUIRED":
            return
        try:
            # A newer fault sample also supersedes any delayed healthy sample.
            previous = self._stamp
            stamp = getattr(self.obs, "captured_at", None)
            if type(stamp) in (int, float) and self._boot_at < stamp <= self._observed_at:
                require(previous is None or stamp > previous, "STALE_READING")
                self._stamp = stamp
            self._check_device(h)
            if self._received is not None and (stamp - previous >= STOP_FRESH_S or
                                               self._observed_steady - self._received >= STOP_FRESH_S):
                self.changed()
            self._received = self._observed_steady
            if s.get("cancel_reason") and not s["charge_id"]:
                return self._finish("CANCELED", s["cancel_reason"])
            if h["stage"] == "RESUME_PENDING":
                self._next_path()  # Prove the rejoin before consuming the approvals.
        except ValueError as exc:
            if self._received is not None:
                self.changed()
            self._received = None
            if h.get("blocked") != str(exc):
                self.event("HANDOFF_BLOCKED", reason=str(exc))
                h["blocked"] = str(exc)
            return
        h.pop("blocked", None)
        if h["stage"] == "RESUME_PENDING":
            # Issue the first new intent in this same transaction and verified sample.
            del s["handoff"]
            super()._control("resume", {})
            super()._advance()

    def snapshot(self):
        with self.lock:
            result = super().snapshot()
            if h := self.state.get("handoff"):
                result["handoff"] = {k: h[k] for k in ("stage", "charge_id", "blocked") if k in h}
            return result
