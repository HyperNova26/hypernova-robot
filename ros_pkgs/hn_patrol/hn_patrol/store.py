# SPDX-License-Identifier: Apache-2.0
"""Single SQLite writer. All mutation, intent and event writes share one transaction."""
import fcntl
import json
import sqlite3
import threading
from contextlib import contextmanager


def encode(value):
    return json.dumps(value, allow_nan=False, ensure_ascii=False, sort_keys=True, separators=(",", ":"))


SCHEMA = """
PRAGMA foreign_keys=ON;
PRAGMA journal_mode=WAL;
CREATE TABLE IF NOT EXISTS machine(id INTEGER PRIMARY KEY CHECK(id=1), mode TEXT, state TEXT);
CREATE TABLE IF NOT EXISTS routes(
  id INTEGER PRIMARY KEY, family INTEGER, revision INTEGER, name TEXT, map_version TEXT,
  segments TEXT, access TEXT, token TEXT, approved INTEGER DEFAULT 0, current INTEGER DEFAULT 1,
  UNIQUE(family,revision));
CREATE TABLE IF NOT EXISTS schedules(
  id INTEGER PRIMARY KEY, route_id INTEGER REFERENCES routes, scheduled_at REAL,
  weekdays TEXT, active INTEGER DEFAULT 1);
CREATE TABLE IF NOT EXISTS queue_items(
  id INTEGER PRIMARY KEY, name TEXT, kind TEXT, route_id INTEGER REFERENCES routes,
  scheduled_at REAL, schedule_id INTEGER REFERENCES schedules, rank INTEGER,
  status TEXT, reason TEXT DEFAULT '', run_id TEXT, parent_id INTEGER REFERENCES queue_items,
  UNIQUE(schedule_id, scheduled_at));
CREATE UNIQUE INDEX IF NOT EXISTS single_robot ON queue_items((1)) WHERE status='RUNNING';
CREATE UNIQUE INDEX IF NOT EXISTS one_charge ON queue_items(parent_id)
  WHERE kind='CHARGE' AND status IN ('PENDING','RUNNING','HELD');
CREATE TABLE IF NOT EXISTS runs(
  id TEXT PRIMARY KEY, item_id INTEGER REFERENCES queue_items, route_id INTEGER REFERENCES routes,
  name TEXT, status TEXT, attempt INTEGER, started_at REAL, ended_at REAL, reason TEXT,
  initial_soc REAL, final_soc REAL, provenance TEXT);
CREATE TABLE IF NOT EXISTS run_routes(
  run_id TEXT PRIMARY KEY REFERENCES runs, revision INTEGER NOT NULL, segments TEXT NOT NULL, access TEXT NOT NULL);
CREATE TABLE IF NOT EXISTS visits(
  run_id TEXT REFERENCES runs, attempt INTEGER, idx INTEGER, name TEXT, at REAL,
  result TEXT, evidence TEXT, goal_id TEXT, PRIMARY KEY(run_id,attempt,idx));
CREATE TABLE IF NOT EXISTS charges(
  item_id INTEGER PRIMARY KEY REFERENCES queue_items, run_id TEXT REFERENCES runs,
  kind TEXT, pack TEXT, initial_soc REAL, required_soc REAL, created_at REAL,
  docked_at REAL, started_at REAL, ended_at REAL, separated_at REAL, final_soc REAL);
CREATE TABLE IF NOT EXISTS requests(id TEXT PRIMARY KEY, body TEXT, result TEXT);
CREATE TABLE IF NOT EXISTS events(
  id INTEGER PRIMARY KEY, at REAL, run_id TEXT, kind TEXT, detail TEXT,
  ack_by TEXT, note TEXT, ack_at REAL);
CREATE TABLE IF NOT EXISTS samples(
  id INTEGER PRIMARY KEY, run_id TEXT REFERENCES runs, at REAL, attempt INTEGER, goal_id TEXT,
  x REAL, y REAL, yaw REAL, speed REAL, soc REAL, control TEXT, command TEXT);
CREATE INDEX IF NOT EXISTS samples_by_run ON samples(run_id,id);
CREATE INDEX IF NOT EXISTS events_by_run ON events(run_id,id);
"""


class Reader:
    """Shared row mapping for a writer and a separate snapshot connection."""

    def __init__(self, db):
        self.db = db

    def one(self, sql, *values):
        row = self.db.execute(sql, values).fetchone()
        return dict(row) if row else None

    def rows(self, sql, *values):
        return [dict(r) for r in self.db.execute(sql, values)]


class Store(Reader):
    def __init__(self, path):
        self.lock = threading.RLock()
        # Different gateway processes must not hold divergent in-memory goals for the same robot.
        self.owner = None if str(path) == ":memory:" else open(path, "a+b")
        try:
            if self.owner:
                fcntl.flock(self.owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.db = sqlite3.connect(path, isolation_level=None, check_same_thread=False, timeout=1)
            self.db.row_factory = sqlite3.Row
            self.db.executescript(SCHEMA)
        except Exception:
            self.close()
            raise
        self.storage_fault = False

    def write(self, sql, *values):
        return self.db.execute(sql, values).lastrowid

    @contextmanager
    def transaction(self):
        with self.lock:
            if self.storage_fault:
                raise ValueError("STORAGE")
            previous = encode(self.state)
            try:
                self.db.execute("BEGIN IMMEDIATE")
                yield
                current = encode(self.state)
                if current != previous:
                    self.write("UPDATE machine SET state=? WHERE id=1", current)
                self.db.commit()
            except Exception as exc:
                self.state = json.loads(previous)
                if self.db.in_transaction:
                    self.db.rollback()
                if isinstance(exc, sqlite3.Error):
                    self.storage_fault = True
                    self.state.update(queue_state="HELD", phase="HELD", reason="STORAGE", goal=None)
                    raise ValueError("STORAGE") from exc
                raise

    def close(self):
        with self.lock:
            if hasattr(self, "db"):
                self.db.close()
            if self.owner:
                self.owner.close()
