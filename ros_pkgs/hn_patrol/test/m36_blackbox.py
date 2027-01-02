# SPDX-License-Identifier: Apache-2.0
"""SIM only. Mirror the motor peer and this round's MCU reply after control."""
from contextlib import closing
from dataclasses import dataclass
import json
import math
from queue import Full, Queue
import sqlite3
from threading import Event, Thread

from hn_patrol.blackbox import pack_signals, path_for, validate_names


_SCHEMA = """
PRAGMA journal_mode=WAL;
PRAGMA synchronous=NORMAL;
CREATE TABLE missions(
  run_id TEXT PRIMARY KEY, board TEXT, joints TEXT, frames INTEGER, confirmed_frames INTEGER,
  first_step INTEGER, last_step INTEGER, dropped INTEGER, sealed INTEGER);
CREATE TABLE frames(
  run_id TEXT, step INTEGER, at REAL, seq INTEGER, attempt INTEGER, phase TEXT,
  fault TEXT, command_valid INTEGER, feedback_valid INTEGER, signals BLOB,
  PRIMARY KEY(run_id, step)) WITHOUT ROWID;
"""


@dataclass(frozen=True, slots=True)
class _Sample:
    """Values owned by the writer once the control thread returns."""
    run: str
    step: int
    at: float
    seq: int
    attempt: int
    phase: str
    fault: str
    target: tuple[float, ...]
    report: dict | None
    now_us: int
    dropped: int

    @classmethod
    def capture(cls, step, at, intent, drive, dropped):
        # The motor peer exposes the quantized GO target and NaN for an inactive axis.
        target = tuple(drive.world.drives.target.tolist())
        report = None
        if not drive.halt:
            # Never reuse a prior reply during braking or local MCU support.
            report = drive.report.copy()
            for key in ("if12", "q", "dq", "tau"):
                if isinstance(report.get(key), list):
                    report[key] = tuple(report[key])
        return cls(run=intent["run"], step=step, at=at, seq=drive.seq, attempt=intent["attempt"],
                   phase=intent["phase"], fault=drive.fault, target=target, report=report,
                   now_us=drive.now, dropped=dropped)


class JointRecorder:
    """One producer, bounded nonblocking queue and a separate SQLite owner."""
    def __init__(self, database, board, names, *, decode, capacity=128):
        validate_names(names)
        if capacity <= 0:
            raise ValueError("expected a bounded queue")
        self.path, self.board, self.names = path_for(database), board, json.dumps(names)
        self.decode = decode
        self.queue = Queue(capacity)
        self.started = Event()
        self.thread = Thread(target=self._write, name="SIM-joint-recorder", daemon=True)
        self.failure = None
        self.active = None
        self.dropped = {}

    def __enter__(self):
        self.path.touch(exist_ok=False)
        self.thread.start()
        if not self.started.wait(5.) or self.failure:
            raise RuntimeError("joint recorder unavailable") from self.failure
        return self

    def capture(self, step, at, intent, drive):
        # Use the owner at dispatch. Patrol may already have completed this job
        # or moved to the next one by the time the observer runs.
        run = intent and intent["run"]
        if not run and not self.active:
            return
        sample = _Sample.capture(step, at, intent, drive, self.dropped.get(run, 0)) if run else None
        try:
            self.queue.put_nowait((self.active if run != self.active else None, sample))
            self.active = run
        except Full:
            if run:
                self.dropped[run] = self.dropped.get(run, 0) + 1

    def _write(self):
        try:
            with closing(sqlite3.connect(self.path)) as db:
                db.executescript(_SCHEMA)
                self.started.set()
                while True:
                    item = self.queue.get()
                    if item is None:
                        break
                    seal, sample = item
                    with db:
                        if seal:
                            db.execute("UPDATE missions SET sealed=1,dropped=? WHERE run_id=?",
                                       (self.dropped.get(seal, 0), seal))
                        if sample:
                            self._append(db, sample)
                with db:
                    for run, count in self.dropped.items():
                        db.execute("UPDATE missions SET dropped=? WHERE run_id=?", (count, run))
                    db.execute("UPDATE missions SET sealed=1")
        except Exception as exc:
            self.failure = exc
            self.started.set()

    def _append(self, db, sample: _Sample):
        # Validate the same five wire frames and session the next host tick
        # consumes, even when this was the final tick of the mission.
        try:
            feedback = (self.decode(sample.report, sample.seq+1, sample.now_us)
                        if sample.report is not None else None)
        except ValueError:
            feedback = None
        valid = feedback is not None
        payload = pack_signals(sample.target, feedback)
        command_valid = all(map(math.isfinite, sample.target))
        db.execute("INSERT INTO frames VALUES(?,?,?,?,?,?,?,?,?,?)",
                   (sample.run, sample.step, sample.at, sample.seq, sample.attempt, sample.phase,
                    sample.fault, command_valid, valid, payload))
        db.execute("""INSERT INTO missions VALUES(?,?,?,1,?,?,?,?,0)
                      ON CONFLICT(run_id) DO UPDATE SET frames=frames+1,
                      confirmed_frames=confirmed_frames+excluded.confirmed_frames,
                      last_step=excluded.last_step,dropped=excluded.dropped,sealed=0""",
                   (sample.run, self.board, self.names, valid, sample.step, sample.step, sample.dropped))

    def __exit__(self, exc_type, exc, tb):
        # Only drain after the control loop and its independent STOP have ended.
        if not self.failure:
            try:
                self.queue.put(None, timeout=3.)
            except Full as failure:
                self.failure = failure
        self.thread.join(5.)
        if self.failure or self.thread.is_alive() or self.dropped:
            error = RuntimeError(f"SIM joint evidence incomplete: dropped={sum(self.dropped.values())}")
            if exc is None:
                raise error from self.failure
            exc.add_note(str(error))
