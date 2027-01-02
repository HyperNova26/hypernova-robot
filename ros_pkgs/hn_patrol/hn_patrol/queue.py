# SPDX-License-Identifier: Apache-2.0
"""Immutable route revisions, idempotent requests and Korea-local recurring schedules."""
import hashlib
import json
from datetime import datetime, timedelta, timezone

from .store import Store, encode

KST = timezone(timedelta(hours=9))


def require(test, reason):
    if not test:
        raise ValueError(reason)


def route_token(key, revision, version, segments, access):
    payload = encode([key, revision, version, segments, access])
    return hashlib.sha256(payload.encode()).hexdigest()


def decode_route(row, key, version, token):
    try:
        segments, access = json.loads(row["segments"]), json.loads(row["access"])
        actual = route_token(key, row["revision"], version, segments, access)
    except (TypeError, ValueError, RecursionError) as exc:
        raise ValueError("APPROVAL_TOKEN") from exc
    require(actual == token, "APPROVAL_TOKEN")
    return dict(row, segments=segments, access=access)


def timestamp(value):
    require(type(value) in (int, float) and 0 <= value <= 4102444800, "SCHEDULE_TIME")
    return value


def next_day(at, weekdays, include_today=False):
    date = datetime.fromtimestamp(at, KST)
    for n in range(0 if include_today else 1, 8):
        if (date.weekday() + n) % 7 in weekdays:
            return at + n * 86400
    raise ValueError("WEEKDAYS")


class Queue(Store):
    def event(self, kind, *, scoped=True, **detail):
        return self.write("INSERT INTO events(at,run_id,kind,detail) VALUES(?,?,?,?)",
                          self.clock(), self.state["run_id"] if scoped else None, kind, encode(detail))

    def events(self, after=0, limit=200):
        with self.lock:
            data = self.rows("SELECT * FROM events WHERE id>? ORDER BY id LIMIT ?", after, min(limit, 1000))
            for row in data:
                row["detail"] = json.loads(row["detail"])
            return data

    def changed(self):
        self.state["queue_version"] += 1

    def command(self, request_id, action, **params):
        require(isinstance(request_id, str) and 0 < len(request_id) <= 128, "REQUEST_ID")
        body = encode([action, params])
        with self.transaction():
            cached = self.one("SELECT * FROM requests WHERE id=?", request_id)
            if cached:
                require(cached["body"] == body, "REQUEST_CONFLICT")
                return json.loads(cached["result"])
            if action != "stop":
                require(params.pop("expected_queue_version", self.state["queue_version"]) ==
                        self.state["queue_version"], "QUEUE_VERSION")
                require(params.pop("run_id", self.state["run_id"]) == self.state["run_id"], "RUN_CHANGED")
            try:
                result = self._dispatch(action, params)
            except (TypeError, KeyError, AttributeError, OverflowError) as exc:
                raise ValueError("INVALID_ARGUMENT") from exc
            self.write("INSERT INTO requests VALUES(?,?,?)", request_id, body, encode(result))
            scoped = action in ("stop", "pause", "return", "resume", "confirm_position") or (
                action == "cancel" and params.get("item_id", self.state["item"]) in
                (self.state["item"], self.state["charge_id"]))
            self.event("REQUEST", scoped=scoped, request_id=request_id, action=action, result=result)
            return result

    def _route(self, rid, approved=True, *, allow_old_map=False):
        require(type(rid) is int, "ROUTE_ID")
        r = self.one("SELECT * FROM routes WHERE id=?", rid)
        require(r and r["current"], "ROUTE_REVISION")
        require(allow_old_map or r["map_version"] == self.map.version, "MAP_CHANGED")
        require(not approved or r["approved"], "APPROVAL_REQUIRED")
        return r

    def _route_segments(self, points, home):
        return self.map.route(points, self.map.station if home is None else home)

    def _save(self, name, points, home=None, route_id=None):
        require(isinstance(name, str) and 0 < len(name.strip()) <= 100, "NAME")
        require(isinstance(points, list) and 0 < len(points) <= 200, "POINTS")
        prior = self._route(route_id, False, allow_old_map=True) if route_id is not None else None
        if prior:
            self._retire(route_id)
        segments = self._route_segments(points, home)
        access = self.map.plan([segments[-1]["x"], segments[-1]["y"]], self.map.station)
        revision = prior["revision"] + 1 if prior else 1
        key = self.write("INSERT INTO routes(family,revision,name,map_version,segments,access) VALUES(?,?,?,?,?,?)",
                         prior["family"] if prior else None, revision, name.strip(), self.map.version,
                         encode(segments), encode(access))
        token = route_token(key, revision, self.map.version, segments, access)
        self.write("UPDATE routes SET family=coalesce(family,id),token=? WHERE id=?", token, key)
        return {"route_id": key, "token": token}

    def _retire(self, rid):
        require(not self.one("SELECT id FROM queue_items WHERE route_id=? AND status IN ('RUNNING','HELD')", rid),
                "ACTIVE_REVISION")
        self.write("UPDATE routes SET current=0,approved=0 WHERE id=?", rid)
        self.write("UPDATE schedules SET active=0 WHERE route_id=?", rid)
        self.write("UPDATE queue_items SET status='CANCELED',reason='SUPERSEDED' WHERE route_id=? AND status='PENDING'",
                   rid)
        self.changed()

    def _enqueue(self, route_id, scheduled_at=None, schedule_id=None, missed=False):
        route = self._route(route_id)
        due = self.clock() if scheduled_at is None else timestamp(scheduled_at)
        item = self.write("""INSERT INTO queue_items(name,kind,route_id,scheduled_at,schedule_id,status,reason)
                             VALUES(?,'PATROL',?,?,?,?,?)""", route["name"], route_id, due, schedule_id,
                          "CANCELED" if missed else "PENDING", "MISSED" if missed else "")
        self.changed()
        self.event("MISSED" if missed else "QUEUED", scoped=False, item_id=item, scheduled_at=due, route_id=route_id)
        return item

    def _due(self, now, missed=False):
        for s in self.rows("SELECT * FROM schedules WHERE active AND scheduled_at<=?", now):
            try:
                self._route(s["route_id"])
            except ValueError as exc:
                self.write("UPDATE schedules SET active=0 WHERE id=?", s["id"])
                self.event("SCHEDULE_DISABLED", scoped=False, schedule_id=s["id"], reason=str(exc))
                self.changed()
                continue
            due = s["scheduled_at"]
            weekdays = json.loads(s["weekdays"])
            while due <= now:
                self._enqueue(s["route_id"], due, s["id"], missed)
                due = next_day(due, weekdays)
            self.write("UPDATE schedules SET scheduled_at=? WHERE id=?", due, s["id"])

    def _dispatch(self, action, a):
        if action == "save":
            return self._save(**a)
        if action in ("approve", "delete"):
            route = self._route(a["route_id"], False, allow_old_map=action == "delete")
            if action == "approve":
                require(a["token"] == route["token"], "APPROVAL_TOKEN")
                decode_route(route, route["id"], self.map.version, a["token"])
                self.write("UPDATE routes SET approved=1 WHERE id=?", route["id"])
            else:
                self._retire(route["id"])
        elif action == "enqueue":
            return {"item_id": self._enqueue(a["route_id"], a.get("scheduled_at"))}
        elif action == "schedule":
            self._route(a["route_id"])
            weekdays = a["weekdays"]
            require(isinstance(weekdays, list) and weekdays and
                    all(type(n) is int and 0 <= n <= 6 for n in weekdays), "WEEKDAYS")
            at = next_day(timestamp(a["scheduled_at"]), weekdays, True)
            require(at >= self.clock() - 1, "SCHEDULE_PAST")
            sid = self.write("INSERT INTO schedules(route_id,scheduled_at,weekdays) VALUES(?,?,?)",
                             a["route_id"], at, encode(sorted(set(weekdays))))
            self.changed()
            return {"schedule_id": sid}
        elif action == "unschedule":
            sid = a["schedule_id"]
            require(self.one("SELECT id FROM schedules WHERE id=? AND active", sid), "NO_SCHEDULE")
            self.write("UPDATE schedules SET active=0 WHERE id=?", sid)
            self.write("""UPDATE queue_items SET status='CANCELED',reason='UNSCHEDULED'
                          WHERE schedule_id=? AND status='PENDING'""", sid)
            if self.state["charge_id"] and not self.state["started"] and self.one(
                    "SELECT id FROM queue_items WHERE id=? AND schedule_id=?", self.state["item"], sid):
                self._cancel("UNSCHEDULED")
            self.changed()
        elif action == "reorder":
            ids = a["ids"]
            require(isinstance(ids, list) and all(type(k) is int for k in ids), "PENDING_ONLY")
            pending = self.rows("SELECT id FROM queue_items WHERE status='PENDING'")
            require(sorted(ids) == sorted(r["id"] for r in pending), "PENDING_ONLY")
            for rank, key in enumerate(ids):
                self.write("UPDATE queue_items SET rank=? WHERE id=?", rank, key)
            self.changed()
        elif action == "ack":
            require(a["operator"].strip() and len(a["operator"]) <= 100 and len(a.get("note", "")) <= 1000,
                    "ACK_OPERATOR")
            result = self.db.execute("UPDATE events SET ack_by=?,note=?,ack_at=? WHERE id=? AND ack_by IS NULL",
                                     (a["operator"], a.get("note", ""), self.clock(), a["event_id"]))
            require(result.rowcount == 1, "ACK_UNKNOWN_OR_REPEAT")
        else:
            self._control(action, a)
        return {"ok": True}

    def pending(self, now):
        return self.rows("""SELECT * FROM queue_items WHERE status='PENDING'
                            ORDER BY scheduled_at>?,rank IS NULL,rank,scheduled_at,id""", now)
