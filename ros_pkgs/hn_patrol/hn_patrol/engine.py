# SPDX-License-Identifier: Apache-2.0
"""One robot, one writer. All navigation intents become visible after SQLite commit."""
from collections import deque
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import time
import uuid

from .energy import Energy, RESERVE, decision, fraction
from .handoff import unfinished
from .inspection import classify_panel, evidence_id
from .queue import Queue, decode_route, require
from .store import encode


INSPECTION_WINDOW_S = 10.
STOP_FRESH_S = .2


@dataclass(frozen=True)
class Observation:
    x: float
    y: float
    yaw: float = 0.0
    speed: float = 0.0
    stopped: bool = True   # Already qualified over a full stable interval by the adapter.
    soc: float | None = 0.9
    safe: bool = True
    connected: bool = True
    fault: str = ""
    obstacle: bool = False
    station_available: bool = True
    docked: bool | None = False
    charging: bool | None = False
    pack: str = "sim-6s"
    control: str = "AUTO"
    command: tuple = (0., 0., 0.)
    angular_speed: float = 0.
    nav_fault: str = ""

    @property
    def xy(self):
        return [self.x, self.y]

    @property
    def still(self):
        return self.stopped and abs(self.speed) < .02 and abs(self.angular_speed) < .05

    @property
    def block(self):
        return self.state_block or self.nav_fault

    @property
    def state_block(self):
        """Navigation may be unavailable while independent stop feedback is valid."""
        if not self.safe or self.fault:
            return self.fault or "UNSAFE"
        if not self.connected:
            return "DISCONNECTED"
        if not fraction(self.soc) or not self.pack:
            return "ENERGY_UNKNOWN"
        if not all(math.isfinite(v) for v in (self.x, self.y, self.yaw, self.speed, self.angular_speed)):
            return "STATE_INVALID"
        return ""


def length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def join(*paths):
    result = []
    for path in paths:
        for xy in path:
            if not result or math.dist(result[-1], xy) > 1e-7:
                result.append(xy)
    return result


def initial(version=0):
    return dict(queue_state="DISARMED", queue_version=version, phase="IDLE", reason="", goal=None,
                run_id=None, item=None, charge_id=None, started=False, idx=0, attempt=0,
                required_soc=None, remaining_m=0., eta_s=0., last_goal=None, interrupted=False,
                obstacle_since=None, depart_path=[], return_path=[], early=False, access=[])


class Patrol(Queue):
    def __init__(self, db_path, campus, mode="MOCK", *, clock=time.time, energy=Energy(),
                 nav2_costmap=None, web_nav2=False):
        require(mode in ("MOCK", "SIM"), "SIMULATION_ONLY")
        require(not web_nav2 or mode == "SIM", "WRONG_ENVIRONMENT")
        self.control_version = f"M5-{mode}-1"
        self.campus_status = None
        self.sim_firmware = None
        if web_nav2:
            self.control_version = "M8-Web-Nav2" if campus._synthetic else "M9-Web-Campus-v3"
        # Fail before creating or recovering a queue. A previous run's verdict
        # cannot authorize a new campus SIM instance.
        self.nav2_check = campus.check_nav2_costmap(nav2_costmap) if mode == "SIM" else None
        super().__init__(db_path)
        self.map, self.mode, self.clock, self.energy = campus, mode, clock, energy
        sources = sorted(Path(__file__).parent.glob("*.py"))
        self.code_id = hashlib.sha256(b"".join(src.read_bytes() for src in sources)).hexdigest()
        self.obs = None
        self._observed_at = self._observed_steady = None
        self._last_sample = None
        self._trail = deque(maxlen=2000)
        self._trail_run = None
        self._trail_cursor = 0
        self._cached = None
        self._cached_source = None
        self.state = initial()
        try:
            with self.transaction():
                self._restore(mode)
        except Exception:
            self.close()
            raise

    def _restore(self, mode):
        old = self.one("SELECT mode,state FROM machine WHERE id=1")
        if old:
            require(old["mode"] == mode, "WRONG_ENVIRONMENT")
            self.state = json.loads(old["state"])
            self._hold("RESTART")
            if self.state.get("cancel_reason"):
                self.state["phase"] = "STOPPING"
            self._due(self.clock(), missed=True)
        else:
            self.write("INSERT INTO machine VALUES(1,?,?)", mode, encode(self.state))

    def record_nav_event(self, run_id, entry):
        """Called by the live SIM adapter inside its single-writer transaction."""
        require(self.mode == "SIM" and run_id and run_id == entry["identity"][1], "RUN_CHANGED")
        self.write("INSERT INTO events(at,run_id,kind,detail) VALUES(?,?,?,?)",
                   self.clock(), run_id, "NAV2", encode(entry))

    def enable_sensor_inspection(self):
        """Opt in before dispatch. Restoring the queue must not restore synthetic NORMAL."""
        with self.transaction():
            require(self.mode == "SIM", "SIM_ONLY")
            require(self.state.get("sensor_inspection") or not self.state["run_id"], "RUN_CHANGED")
            self.state["sensor_inspection"] = True

    def _hold(self, reason):
        s = self.state
        if s["queue_state"] == "HELD" and s["phase"] == "HELD" and s["reason"] == reason:
            return
        if s["goal"]:
            self.event("REVOKE", goal_id=s["goal"]["id"], reason=reason)
        if s["charge_id"] and s["phase"] == "CHARGING":
            self.event("CHARGE_END_REQUESTED", charge_id=s["charge_id"], reason=reason)
        s.update(queue_state="HELD", phase="HELD", reason=reason, goal=None, obstacle_since=None)
        # A hold may supersede another one (e.g. OBSTACLE → INTERVENTION).
        # While charging, only the child changes. The parent still needs charge.
        self.write("UPDATE queue_items SET status='HELD',reason=? WHERE id=? AND status IN ('RUNNING','HELD')",
                   reason, s["charge_id"] or s["item"])
        self.write("UPDATE runs SET status='HELD',reason=? WHERE id=?", reason, s["run_id"])
        self.changed()
        self.event("HELD", reason=reason, next_index=s["idx"])

    def _cancel(self, reason):
        s = self.state
        self._hold(reason)
        if s["item"]:
            s.update(phase="STOPPING", cancel_reason=reason)
            self.event("STOP_REQUESTED", reason=reason)

    def _control(self, action, a):
        s = self.state
        if action == "stop":
            self._cancel("STOP")
        elif action == "pause":
            require(s["phase"] != "STOPPING", "STOPPING")
            self._hold("PAUSED")
        elif action == "cancel":
            key = a.get("item_id", s["item"])
            require(key is not None, "NO_JOB")
            if key in (s["item"], s["charge_id"]):
                require(s["phase"] != "STOPPING", "STOPPING")
                self._cancel("CANCELED")
            else:
                change = self.db.execute("""UPDATE queue_items SET status='CANCELED',reason='CANCELED'
                                            WHERE id=? AND status='PENDING'""", (key,))
                require(change.rowcount == 1, "NOT_PENDING")
                self.changed()
        elif action == "arm":
            require(not s["item"], "RESUME_REQUIRED")
            if self.obs:
                require(not self.obs.block and self.obs.control not in ("ERROR", "ESTOP", "TELEOP"),
                        "WAIT_FOR_SAFE_STOP")
            s.update(queue_state="ARMED", phase="IDLE", reason="")
            self.changed()
        elif action in ("resume", "return"):
            require(s["phase"] != "STOPPING" and not s.get("cancel_reason"), "STOPPING")
            require(s["item"] and (s["queue_state"] == "HELD" or action == "return"), "NOT_HELD")
            require(self.obs and not self.obs.block and (self.obs.still or action == "return")
                    and self.obs.control not in ("TELEOP", "ERROR", "ESTOP"),
                    "WAIT_FOR_SAFE_STOP")
            self._check_route()
            require(self.obs.pack == s["pack"], "PACK_CHANGED")
            require(self.obs.docked is False and self.obs.charging is False, "NOT_SEPARATED")
            if action == "return":
                require(not s["charge_id"], "CHARGE_ACTIVE")
                require(not s["early"], "ALREADY_RETURNING")
                if s["goal"]:
                    self.event("REVOKE", goal_id=s["goal"]["id"], reason="EARLY_RETURN")
                s.update(early=True, return_path=self._backtrack())
                self._return_estimate(s["return_path"])
            elif not s["charge_id"] and not s["early"]:
                self._next_path()  # Reject rejoining an unrelated corridor before rearming.
            elif s["charge_id"]:
                # The prior contact cycle remains in the event log. A new
                # attempt must establish its own dock, current and release.
                prior = self.one("SELECT * FROM charges WHERE item_id=?", s["charge_id"])
                self.event("CHARGE_RETRY", previous=prior, attempt=s["attempt"]+1)
                self.write("""UPDATE charges SET docked_at=NULL,started_at=NULL,ended_at=NULL,
                              separated_at=NULL,final_soc=NULL WHERE item_id=?""", s["charge_id"])
            s.update(queue_state="ARMED", reason="", phase="PREPARE", attempt=s["attempt"] + 1, goal=None)
            self.write("UPDATE queue_items SET status='RUNNING',reason='' WHERE id=?", s["charge_id"] or s["item"])
            self.write("UPDATE runs SET status='RUNNING',attempt=?,reason='' WHERE id=?", s["attempt"], s["run_id"])
            self.changed()
            self.event("REACTIVATED", attempt=s["attempt"], early=s["early"])
        else:
            raise ValueError("UNKNOWN_ACTION")

    def _check_route(self):
        row = self.one("""SELECT r.*,q.route_id FROM routes r JOIN queue_items q ON r.id=q.route_id
                          WHERE q.id=?""", self.state["item"])
        require(row and row["approved"] and row["current"] and row["map_version"] == self.map.version,
                "MAP_OR_APPROVAL")
        require(row["token"] == self.state.get("selected_token", row["token"]), "APPROVAL_TOKEN")
        # An ID alone cannot prove that the stored revision still matches the
        # operator's approval. Keep the untouched row separate from decoded paths.
        if row != self._cached_source:
            decoded = decode_route(row, row["id"], self.map.version, row["token"])
            self.map.approval(decoded["segments"])
            self._cached = decoded
            self._cached_source = row
        return self._cached

    def _select(self):
        s, o = self.state, self.obs
        due = self.pending(self.clock())
        if not due or due[0]["scheduled_at"] > self.clock():
            s["reason"] = "SCHEDULED" if due else ""
            return
        if not o.still or o.control == "TELEOP":
            s["reason"] = "WAIT_FOR_SAFE_STOP"
            return
        if o.docked is not False or o.charging is not False:
            return self._hold("NOT_SEPARATED")
        job = due[0]
        try:
            self._route(job["route_id"])
        except ValueError as e:
            return self._hold(str(e))
        if math.dist(o.xy, self.map.station) > .2:
            if not s["access"] or math.dist(o.xy, s["access"][0]) > .2:
                return self._hold("NO_APPROVED_ACCESS")
        else:
            s["access"] = []
        run = uuid.uuid4().hex
        s.update(item=job["id"], run_id=run, phase="PREPARE", reason="", attempt=1, pack=o.pack)
        self._last_sample = None
        self.write("UPDATE queue_items SET status='RUNNING',run_id=? WHERE id=?", run, job["id"])
        meta = dict(mode=self.mode, robot="HYPER-v1", map_version=self.map.version, energy=self.energy.version,
                    pack=o.pack, firmware=None, control=self.control_version, code_sha256=self.code_id,
                    parameters=vars(self.energy), joint_feedback=None)
        if self.sim_firmware and self.mode == "SIM":
            meta.update(firmware=self.sim_firmware, joint_feedback="IF12_GO_SIM_12")
        if self.campus_status:
            meta["campus"] = self.campus_status()
        if s.get("sensor_inspection"):
            meta["inspection"] = "SIM_PANEL"
        self.write("""INSERT INTO runs(id,item_id,route_id,name,status,attempt,started_at,initial_soc,provenance)
                      VALUES(?,?,?,?,'RUNNING',1,?,?,?)""",
                   run, job["id"], job["route_id"], job["name"], self.clock(), o.soc, encode(meta))
        self.changed()
        # Persist the exact inspected revision in the selection transaction.
        # Invalid selections have no approved snapshot and cannot be resumed.
        try:
            route = self._check_route()
        except ValueError:
            s["selected_token"] = None
            raise
        s["selected_token"] = route["token"]
        self.write("INSERT INTO run_routes VALUES(?,?,?,?)", run, route["revision"],
                   encode(route["segments"]), encode(route["access"]))
        self.event("SELECTED", item_id=job["id"], route_id=job["route_id"], token=route["token"], snapshot=True)

    def _finish(self, status, reason):
        s, o = self.state, self.obs
        normal = status == "SUCCEEDED"
        if s["charge_id"]:
            self.write("UPDATE queue_items SET status='CANCELED',reason=? WHERE id=?", reason, s["charge_id"])
            self.write("UPDATE charges SET separated_at=?,final_soc=? WHERE item_id=? AND separated_at IS NULL",
                       self.clock(), o.soc, s["charge_id"])
        self.write("UPDATE queue_items SET status=?,reason=? WHERE id=?", status, reason, s["item"])
        self.write("UPDATE runs SET status=?,ended_at=?,reason=?,final_soc=? WHERE id=?",
                   status, self.clock(), reason, o.soc, s["run_id"])
        self.event("FINISHED", status=status, reason=reason, measured_stop=True, xy=o.xy)
        access = self._cached["access"] if normal else []
        self.state = initial(s["queue_version"] + 1)
        if s.get("sensor_inspection"):
            self.state["sensor_inspection"] = True
        self.state.update(queue_state="ARMED" if normal else "HELD", reason=reason,
                          phase="IDLE" if normal else "HELD", access=access)

    def _patrol_path(self, segment):
        s = self.state
        return join(s["access"], s["depart_path"], segment["path"])

    def _next_path(self):
        segment = self._check_route()["segments"][self.state["idx"]]
        return self.map.rejoin(self.obs.xy, dict(segment, path=self._patrol_path(segment)))

    def _station_target(self):
        """One destination identity for both operator review and goal issuance."""
        s = self.state
        require(bool(s["charge_id"]) != bool(s["early"]), "INTERVENTION")
        return ("CHARGE", "CHARGER") if s["charge_id"] else ("RETURN", "EARLY_RETURN")

    def _station_path(self):
        path = self.state["return_path"]
        require(path and math.dist(path[-1], self.map.station) <= 1e-7, "INTERVENTION")
        return self.map.rejoin(self.obs.xy, dict(path=[*path[:-1], self.map.station], map_version=self.map.version))

    def _station_goal(self, path):
        kind, name = self._station_target()
        x, y = self.map.station
        self._goal(path, dict(name=name, x=x, y=y), kind)

    def _backtrack(self):
        """Return along the traversed, approved prefix. Never plan a shortcut to a later visit."""
        s = self.state
        if math.dist(self.obs.xy, self.map.station) <= .2:
            return join([self.obs.xy, self.map.station])
        if s["access"] and self.map.in_corridor(self.obs.xy, dict(path=s["access"], map_version=self.map.version)):
            return self.map.rejoin(self.obs.xy, {"path": s["access"], "map_version": self.map.version})
        segments = self._check_route()["segments"]
        prefix = join(*(entry["path"] for entry in segments[:s["idx"] + 1]))
        return self.map.rejoin(self.obs.xy, {"path": prefix[::-1], "map_version": self.map.version})

    def _goal(self, path, point, kind):
        s = self.state
        path = join(path)
        goal = dict(id=uuid.uuid4().hex, run_id=s["run_id"], attempt=s["attempt"], name=point["name"],
                    x=point["x"], y=point["y"], yaw=point.get("yaw"), radius=point.get("radius", .2),
                    path=path, kind=kind, map_version=self.map.version, cursor=min(1, len(path) - 1))
        s.update(goal=goal, phase="NAV", reason="", last_goal=goal, progress_xy=self.obs.xy,
                 progress_yaw=self.obs.yaw, progress_at=self.clock())
        self.event("GOAL", goal=goal)
        if kind == "PATROL":
            s["started"] = True

    def _remaining_path(self):
        goal = self.state["goal"]
        if not goal:
            return self._next_path()
        path = goal["path"]
        i = goal["cursor"]
        # Use the same two approved edges and swept projection as the live
        # corridor check. A later crossing is never a candidate for progress.
        window = dict(goal, path=path[max(0, i-1):i+2])
        local = self.map.rejoin(self.obs.xy, window)
        if i < len(path) - 1:
            # Rejoining the incoming edge retains the corner immediately
            # before the window end. On a retraced edge ties favour that
            # earlier traversal, so direct corner contact still counts.
            on_next = len(local) == 1 or local[-2] != path[i]
            if on_next or math.dist(self.obs.xy, path[i]) < .035:
                goal["cursor"] = i + 1
        return join(local, path[i+2:])

    def _return_estimate(self, path):
        distance = length(path)
        self.state.update(remaining_m=distance, eta_s=distance / (.45 if self.mode == "SIM" else .5),
                          required_soc=self.energy.cost(distance) + RESERVE)

    def _energy(self):
        s, o = self.state, self.obs
        route = self._check_route()
        segments = route["segments"]
        rest = segments[s["idx"]:]
        total = sum(length(pt["path"]) for pt in segments) + length(route["access"])
        distance = (length(self._remaining_path()) + sum(length(pt["path"]) for pt in rest[1:]) +
                    length(route["access"]))
        count = sum(pt["inspect"] for pt in rest)
        need = self.energy.cost(distance, count)
        station_need = self.energy.cost(total, count)
        s.update(required_soc=need + RESERVE, remaining_m=distance,
                 eta_s=distance / (.45 if self.mode == "SIM" else .5) + count)
        if o.soc + 1e-12 >= need + RESERVE:
            return
        back = self._backtrack()
        choice = decision(o.soc, need, self.energy.cost(length(back)), station_need, o.station_available)
        if choice != "CHARGE":
            self._hold(choice)
            return
        s.update(interrupted=s["started"], return_path=back, required_soc=min(1., station_need + RESERVE))
        if s["goal"]:
            self.event("REVOKE", goal_id=s["goal"]["id"], reason="NEEDS_CHARGE")
        self.write("UPDATE queue_items SET status='HELD',reason='NEEDS_CHARGE' WHERE id=?", s["item"])
        cid = self.write("""INSERT INTO queue_items(name,kind,route_id,scheduled_at,status,parent_id,run_id)
                            VALUES('전정대 충전','CHARGE',?,?,'RUNNING',?,?)""",
                         route["id"], self.clock(), s["item"], s["run_id"])
        s.update(charge_id=cid, phase="BRAKE", goal=None, reason="NEEDS_CHARGE")
        kind = "MID" if s["interrupted"] else "PRE"
        self.write("""INSERT INTO charges(item_id,run_id,kind,pack,initial_soc,required_soc,created_at)
                      VALUES(?,?,?,?,?,?,?)""", cid, s["run_id"], kind, o.pack, o.soc, s["required_soc"], self.clock())
        self.changed()
        self.event("CHARGE_INSERTED", kind_of_charge=kind, soc=o.soc, target=s["required_soc"], next_index=s["idx"])

    def _phase(self, name):
        self.state.update(phase=name, since=self.clock())
        self.event(name, soc=self.obs.soc)

    def _charge_end_feedback(self, cid, now):
        """Record the first confirmed stop time. Return True if current reappears."""
        if self.obs.docked is True:
            self.write("""UPDATE charges SET separated_at=NULL,final_soc=NULL
                          WHERE item_id=? AND separated_at IS NOT NULL""", cid)
        if self.obs.charging is False:
            change = self.db.execute("""UPDATE charges SET ended_at=?
                                        WHERE item_id=? AND started_at IS NOT NULL AND ended_at IS NULL""",
                                     (now, cid))
            if change.rowcount:
                self.event("CHARGE_ENDED", charge_id=cid, soc=self.obs.soc)
        elif self.obs.charging is True:
            change = self.db.execute("""UPDATE charges SET ended_at=NULL,separated_at=NULL,final_soc=NULL
                                        WHERE item_id=? AND ended_at IS NOT NULL""",
                                     (cid,))
            if change.rowcount:
                self.event("CHARGE_RESTARTED", charge_id=cid, soc=self.obs.soc)
                return True
        return False

    def _held_charge_feedback(self, cid, now):
        """Observe a de-energized, open contact without completing or resuming the job."""
        o = self.obs
        self._charge_end_feedback(cid, now)
        if o.docked is False and o.charging is False and o.still:
            released = self.db.execute("""UPDATE charges SET separated_at=?,final_soc=?
                                          WHERE item_id=? AND ended_at IS NOT NULL AND separated_at IS NULL""",
                                       (now, o.soc, cid))
            if released.rowcount:
                self.event("CHARGE_RELEASED_HELD", charge_id=cid, soc=o.soc)

    def _at_station(self):
        self._phase("DOCK")

    def _charge(self):
        s, o, now = self.state, self.obs, self.clock()
        cid = s["charge_id"]
        if not o.station_available:
            return self._hold("INTERVENTION")
        if s["phase"] in ("BRAKE", "PREPARE"):
            if not o.still:
                return
            if math.dist(o.xy, self.map.station) > .2:
                path = self._station_path()
                if self.energy.cost(length(path)) + RESERVE > o.soc + 1e-12:
                    return self._hold("INTERVENTION")
                if o.docked is not False or o.charging is not False:
                    return self._hold("NOT_SEPARATED")
                return self._station_goal(path)
            self._at_station()
        if s["phase"] == "NAV":
            if o.soc + 1e-12 < self.energy.cost(length(self._remaining_path())) + RESERVE:
                return self._hold("INTERVENTION")
            return
        if not o.still or math.dist(o.xy, self.map.station) > .2:
            return self._hold("DOCK_POSITION")
        if s["phase"] == "DOCK":
            if o.docked is True:
                self.write("UPDATE charges SET docked_at=coalesce(docked_at,?) WHERE item_id=?", now, cid)
                self._phase("CHARGING")
                s.update(progress_soc=o.soc, progress_at=now, current_seen=False)
            elif now - s["since"] > 5:
                self._hold("DOCK_TIMEOUT")
        elif s["phase"] == "CHARGING":
            if o.docked is not True:
                return self._hold("DOCK_LOST")
            if o.charging is True:
                if not s["current_seen"]:
                    self.write("UPDATE charges SET started_at=coalesce(started_at,?),ended_at=NULL WHERE item_id=?",
                               now, cid)
                    s["current_seen"] = True
                if o.soc > s["progress_soc"] + 1e-6:
                    s.update(progress_at=now, progress_soc=o.soc)
                if o.soc + 1e-12 >= s["required_soc"]:
                    self.event("CHARGE_TARGET_REACHED", charge_id=cid, soc=o.soc)
                    self.event("CHARGE_END_REQUESTED", charge_id=cid)
                    self._phase("UNDOCK")
            if now - s["progress_at"] > 5:
                self._hold("CHARGE_STALLED")
        elif s["phase"] == "UNDOCK":
            if self._charge_end_feedback(cid, now):
                return self._hold("CHARGE_RESTARTED")
            if o.docked is False and o.charging is False:
                if o.soc + 1e-12 < s["required_soc"]:
                    return self._hold("CHARGE_SHORT")
                self.write("UPDATE charges SET separated_at=?,final_soc=? WHERE item_id=?", now, o.soc, cid)
                self.write("UPDATE queue_items SET status='SUCCEEDED',reason='' WHERE id=?", cid)
                self.event("SEPARATED", charge_id=cid, soc=o.soc)
                s.update(charge_id=None, phase="PREPARE", reason="", access=[], return_path=[])
                s["depart_path"] = join(*(pt["path"] for pt in self._cached["segments"][:s["idx"]]))
                self.changed()
                # The parent no longer waits for a charge. Restore it in
                # this transaction before applying the explicit resume hold.
                self.write("UPDATE queue_items SET status='RUNNING',reason='' WHERE id=?", s["item"])
                if s["interrupted"]:
                    return self._hold("RESUME_REQUIRED")
            elif now - s["since"] > 5:
                self._hold("NOT_SEPARATED")

    def _visit(self, result, evidence, captured_at=None, reading=None):
        s = self.state
        goal = s["last_goal"]
        detail = {}
        if s.get("sensor_inspection") and result != "ARRIVED":
            # A timeout with no callback is still a recorded, unconfirmed visit.
            if reading is None:
                require(result == "UNKNOWN", "INSPECTION_FRAME_REQUIRED")
                reading = classify_panel(None)
            if reading["pixels_b64"] is None:
                captured_at = None
            record = dict(reading, run_id=s["run_id"], attempt=s["attempt"], goal_id=goal["id"],
                          waypoint=goal["name"], waypoint_index=s["idx"], captured_at=captured_at,
                          pose=[*self.obs.xy, self.obs.yaw])
            detail["inspection"] = record
            if evidence == "INSPECTION_TIMEOUT":
                detail["reason"] = evidence
            evidence = evidence_id(record)
        self.write("INSERT INTO visits VALUES(?,?,?,?,?,?,?,?)", s["run_id"], s["attempt"], s["idx"],
                   goal["name"], self.clock(), result, evidence, goal["id"])
        self.event(result, name=goal["name"], evidence=evidence, captured_at=captured_at, xy=self.obs.xy,
                   source=self.mode, severity="WARNING" if result in ("INCIDENT", "UNKNOWN") else "INFO",
                   attempt=s["attempt"], goal_id=goal["id"], **detail)
        if result == "UNKNOWN":
            return self._hold("INSPECTION_UNKNOWN")
        s.update(idx=s["idx"] + 1, access=[], depart_path=[], phase="PREPARE", last_goal=None)
        if s["idx"] == len(self._cached["segments"]):
            self._finish("SUCCEEDED", "")

    def arrive(self, goal_id, run_id, attempt, success=True, *, failure_reason="NAV_FAILED"):
        """Nav2 reports a terminal result. A separate observation must confirm arrival."""
        with self.transaction():
            s, g = self.state, self.state["goal"]
            if not g or (g["id"], g["run_id"], g["attempt"]) != (goal_id, run_id, attempt):
                return False
            if success is not True:
                self._hold(failure_reason)
            else:
                s.update(goal=None, last_goal=g)
                self._phase("VERIFY")
            return True

    def _at_goal(self):
        g, o = self.state["last_goal"], self.obs
        return (math.dist(o.xy, [g["x"], g["y"]]) <= g["radius"] and
                (g["yaw"] is None or abs(math.remainder(o.yaw - g["yaw"], math.tau)) <= .2))

    def inspect(self, result, evidence, *, run_id, attempt, goal_id, captured_at=None):
        """Late or duplicate evidence cannot complete a newer visit."""
        return self._inspect(result, evidence, run_id, attempt, goal_id, captured_at)

    def inspect_frame(self, frame, *, run_id, attempt, goal_id, waypoint, captured_at=None, target_id="panel"):
        """In sensor SIM the adapter supplies pixels, never the inspection verdict."""
        reading = classify_panel(frame)
        if target_id != reading["target_id"]:
            return False
        return self._inspect(reading["result"], reading["sha256"] or "MISSING", run_id, attempt,
                             goal_id, captured_at, reading, waypoint)

    def _inspect(self, result, evidence, run_id, attempt, goal_id, captured_at, reading=None, waypoint=None):
        with self.transaction():
            s, g = self.state, self.state["last_goal"]
            if not g or bool(s.get("sensor_inspection")) != (reading is not None):
                return False
            if reading is not None and (waypoint != g["name"] or type(attempt) is not int):
                return False
            key = run_id, attempt, goal_id
            if key != (g["run_id"], g["attempt"], g["id"]):
                return False
            require(result in ("NORMAL", "INCIDENT", "UNKNOWN"), "INSPECTION_RESULT")
            require(isinstance(evidence, str) and 0 < len(evidence) <= 1024, "EVIDENCE")
            now = self.clock()
            capture_valid = (type(captured_at) in (int, float) and "since" in s
                             and s["since"] <= captured_at <= now)

            def reject(reason):
                self.event("INSPECTION_REJECTED", reason=reason, result=result, evidence=evidence,
                           captured_at=captured_at if capture_valid else None, attempt=attempt, goal_id=goal_id)
                return False

            if s["phase"] != "INSPECT":
                if s["reason"] == "INSPECTION_UNKNOWN" and now - s["since"] >= INSPECTION_WINDOW_S:
                    return reject("INSPECTION_TIMEOUT")
                return False
            if now - s["since"] >= INSPECTION_WINDOW_S:
                reject("INSPECTION_TIMEOUT")
                self._visit("UNKNOWN", "INSPECTION_TIMEOUT")
                return False
            missing = result == "UNKNOWN" and (reading is None or reading["pixels_b64"] is None)
            if not capture_valid and not (missing and captured_at is None):
                return reject("CAPTURE_TIME")
            if (reading is not None and capture_valid and self._observed_at is not None
                    and captured_at < self._observed_at):
                return reject("CAPTURE_TIME")
            if (not self.obs or self.obs.block or not self.obs.still or not self._at_goal() or
                    not 0 <= now - self._observed_at < STOP_FRESH_S or
                    not 0 <= time.monotonic() - self._observed_steady < STOP_FRESH_S):
                return reject("STOP_UNCONFIRMED")
            self._visit(result, evidence, captured_at, reading)
            return True

    def _verify(self):
        s, o = self.state, self.obs
        if not o.still:
            if self.clock() - s["since"] > 5:
                self._hold("STOP_UNCONFIRMED")
            return
        if not self._at_goal():
            return self._hold("ARRIVAL_MISMATCH")
        if s["phase"] == "INSPECT":
            if self.clock() - s["since"] >= INSPECTION_WINDOW_S:
                self._visit("UNKNOWN", "INSPECTION_TIMEOUT")
        elif s["charge_id"]:
            self._phase("BRAKE")
        elif s["early"]:
            self._finish("CANCELED", "EARLY_RETURN")
        elif self._cached["segments"][s["idx"]]["inspect"]:
            self._phase("INSPECT")
        else:
            self._visit("ARRIVED", None)

    def _advance(self):
        s, o = self.state, self.obs
        if s.get("cancel_reason"):
            if s["charge_id"]:
                if o.state_block or o.pack != s["pack"]:
                    return
                self._charge_end_feedback(s["charge_id"], self.clock())
            if o.still and not o.state_block and o.docked is False and o.charging is False:
                self._finish("CANCELED", s["cancel_reason"])
            return
        if s["queue_state"] != "ARMED":
            if s["charge_id"] and not o.state_block and o.pack == s["pack"]:
                self._held_charge_feedback(s["charge_id"], self.clock())
            return
        if o.block or o.control in ("ERROR", "ESTOP", "TELEOP", "PAUSED"):
            return self._hold(o.block or o.control)
        if not self.map.free(*o.xy):
            return self._hold("UNSAFE_POSITION")
        if not s["item"]:
            self._select()
            if not s["item"]:
                return
        if s["pack"] != o.pack:
            return self._hold("PACK_CHANGED")
        self._check_route()
        if s["phase"] not in ("DOCK", "CHARGING", "UNDOCK") and (
                o.docked is not False or o.charging is not False):
            return self._hold("NOT_SEPARATED")
        if s["phase"] in ("VERIFY", "INSPECT"):
            return self._verify()
        if s["phase"] in ("NAV", "PREPARE", "BRAKE", "WAIT_CLEAR") and o.obstacle:
            if s["obstacle_since"] is None:
                s.update(goal=None, obstacle_since=self.clock(), reason="OBSTACLE")
                self._phase("WAIT_CLEAR")
            elif self.clock() - s["obstacle_since"] >= 3:
                self._hold("OBSTACLE")
            return
        if s["phase"] == "WAIT_CLEAR":
            s.update(phase="PREPARE", obstacle_since=None, reason="")
        if s["phase"] == "NAV":
            g = s["goal"]
            if (math.dist(o.xy, s["progress_xy"]) > .04 or
                    abs(math.remainder(o.yaw - s["progress_yaw"], math.tau)) > .05):
                s.update(progress_xy=o.xy, progress_yaw=o.yaw, progress_at=self.clock())
            elif self.clock() - s["progress_at"] > 5:
                return self._hold("NO_PROGRESS")
            # Limit the live projection to the current leg, including its next corner.
            i = g["cursor"]
            if not self.map.in_corridor(o.xy, dict(g, path=g["path"][max(0, i-1):i+2])):
                return self._hold("OFF_ROUTE")
        if s["charge_id"]:
            return self._charge()
        if s["phase"] == "PREPARE" and not o.still:
            return
        if s["early"]:
            path = self._remaining_path() if s["goal"] else self._station_path()
            self._return_estimate(path)
            if s["required_soc"] > o.soc + 1e-12:
                return self._hold("INTERVENTION")
            if not s["goal"]:
                self._station_goal(path)
            return
        self._energy()
        if s["phase"] == "PREPARE":
            self._goal(self._next_path(), self._cached["segments"][s["idx"]], "PATROL")

    def tick(self, observation):
        """One observation and one durable decision. Never dispatch uncommitted intent."""
        if self.storage_fault:
            return None
        try:
            with self.transaction():
                self.obs = o = observation
                now = self.clock()
                self._observed_at, self._observed_steady = now, time.monotonic()
                self._due(now)
                try:
                    self._advance()
                except ValueError as exc:
                    self._hold(str(exc))
                s = self.state
                if (s["run_id"] and (self._last_sample is None or now - self._last_sample >= .099)
                        and not o.block):
                    self.write("""INSERT INTO samples(run_id,at,attempt,goal_id,x,y,yaw,speed,soc,control,command)
                                  VALUES(?,?,?,?,?,?,?,?,?,?,?)""",
                               s["run_id"], now, s["attempt"], (s["last_goal"] or {}).get("id"), *o.xy, o.yaw,
                               o.speed, o.soc, o.control, encode(o.command))
                    self._last_sample = now
                goal = json.loads(encode(s["goal"])) if s["goal"] else None
            return goal
        except ValueError:
            if self.storage_fault:
                return None
            raise

    def _recent_trajectory(self, run):
        """Read only new committed samples. The control thread owns this bounded display cache."""
        if run != self._trail_run:
            self._trail.clear()
            self._trail_run, self._trail_cursor = run, 0
        if run is None:
            return []
        # A nested read must not cache rows that may still roll back.
        transient = self.db.in_transaction
        changes = self.db.execute(
            "SELECT id,x,y FROM samples WHERE run_id=? AND id>? ORDER BY id DESC LIMIT ?",
            (run, 0 if transient else self._trail_cursor, self._trail.maxlen)).fetchall()
        if transient:
            return [(x, y) for _, x, y in reversed(changes)]
        for sample_id, x, y in reversed(changes):
            self._trail.append((x, y))
            self._trail_cursor = sample_id
        # The API still emits JSON arrays. Immutable points keep callers from
        # editing earlier snapshots, without allocating 2,000 pairs per poll.
        return list(self._trail)

    def snapshot(self):
        with self.lock:
            s = self.state
            now = self.clock()
            keys = ("queue_state", "queue_version", "phase", "reason", "run_id", "attempt",
                    "required_soc", "remaining_m", "eta_s", "idx", "charge_id", "item")
            result = {k: s[k] for k in keys}
            g = s["last_goal"] if s["phase"] in ("VERIFY", "INSPECT") else s["goal"]
            routes = []
            for row in self.rows("SELECT * FROM routes WHERE current ORDER BY id"):
                try:
                    route = decode_route(row, row["id"], row["map_version"], row["token"])
                except ValueError:
                    # A corrupt revision cannot be offered as a selectable route.
                    # Keep the queue, stop reason and other routes visible.
                    continue
                route["approved"] = bool(route["approved"] and route["map_version"] == self.map.version)
                routes.append(route)
            active = self.rows("SELECT * FROM queue_items WHERE status IN ('RUNNING','HELD') ORDER BY kind")
            runs = self.rows("SELECT * FROM runs ORDER BY rowid DESC LIMIT 100")
            schedules = self.rows("SELECT * FROM schedules WHERE active ORDER BY scheduled_at")
            for row in schedules:
                row["weekdays"] = json.loads(row["weekdays"])
            trajectory = self._recent_trajectory(s["run_id"])
            last = self.one("SELECT max(id) AS id FROM events")["id"] or 0
            return dict(result, goal=json.loads(encode(g)), mode=self.mode, now=now, routes=routes,
                        map_version=self.map.version, station=list(self.map.station), schedules=schedules,
                        runs=runs, queue=active + self.pending(now), events=self.events(max(0, last-100)),
                        trajectory=trajectory)

    def _report_route(self, run, events):
        selected = [e["detail"] for e in events if e["kind"] == "SELECTED"]
        if not selected:
            return None, "MISSING"
        if len(selected) != 1 or not isinstance(selected[0], dict):
            return None, "INVALID"
        evidence = selected[0]
        if (evidence.get("route_id") != run["route_id"] or evidence.get("item_id") != run["item_id"]
                or ("snapshot" in evidence and evidence["snapshot"] is not True)):
            return None, "INVALID"
        if "snapshot" in evidence:
            row = self.one("SELECT * FROM run_routes WHERE run_id=?", run["id"])
            source = "SNAPSHOT"
        else:
            # Older databases only have the SELECTED event and immutable revision.
            row = self.one("SELECT * FROM routes WHERE id=?", run["route_id"])
            source = "LEGACY"
        if not row:
            return None, "MISSING"
        try:
            return decode_route(row, run["route_id"], run["provenance"]["map_version"], evidence.get("token")), source
        except ValueError:
            return None, "INVALID"

    def report(self, run_id):
        with self.lock:
            run = self.one("SELECT * FROM runs WHERE id=?", run_id)
            require(run, "NO_RUN")
            run["provenance"] = json.loads(run["provenance"])
            events = self.rows("SELECT * FROM events WHERE run_id=? ORDER BY id", run_id)
            for e in events:
                e["detail"] = json.loads(e["detail"])
            route, source = self._report_route(run, events)
            segments = route["segments"] if route else []
            visits = self.rows("SELECT * FROM visits WHERE run_id=? ORDER BY rowid", run_id)
            completed = {v["idx"] for v in visits if v["result"] != "UNKNOWN"}
            missed = [p["name"] for i, p in enumerate(segments) if p["required"] and i not in completed] if route else None
            samples = self.rows("SELECT * FROM samples WHERE run_id=? ORDER BY id", run_id)
            for sample in samples:
                sample["command"] = json.loads(sample["command"])
            trajectory = [[r["x"], r["y"]] for r in samples]
            result = dict(run=run, segments=segments, visits=visits, missed=missed, events=events, samples=samples,
                          trajectory=trajectory, distance_m=length(trajectory), route_evidence=source,
                          revision=route["revision"] if route else None,
                          charges=self.rows("SELECT * FROM charges WHERE run_id=? ORDER BY item_id", run_id))
            result["unfinished"] = unfinished(result)
            return result
