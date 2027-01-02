# SPDX-License-Identifier: Apache-2.0
"""Read bounded, mission-scoped snapshots independently of patrol control."""
from contextlib import closing, contextmanager, suppress
import json
import math
from pathlib import Path
import sqlite3
import struct


# Twelve joint-side GO targets followed by the confirmed IF-12 q, dq and tau.
SIGNALS = struct.Struct("<48d")
# Optional sidecar I/O must not make the rest of a mission report unavailable.
_UNAVAILABLE = (OSError, sqlite3.Error, ValueError, struct.error, TypeError, IndexError)


def path_for(database):
    return Path(str(database) + ".joints.sqlite3")


@contextmanager
def _snapshot(db, run_id):
    filename = db.execute("PRAGMA database_list").fetchone()[2]
    path = path_for(filename)
    if not filename or not path.is_file():
        yield None
        return
    with closing(sqlite3.connect(path.as_uri() + "?mode=ro", uri=True, timeout=.2)) as log:
        log.row_factory = sqlite3.Row
        log.execute("BEGIN")
        meta = log.execute("SELECT * FROM missions WHERE run_id=?", (run_id,)).fetchone()
        if not meta:
            yield None
            return
        names = json.loads(meta["joints"])
        if not isinstance(names, list) or len(names) != 12 or len(set(names)) != 12:
            raise ValueError("invalid axis names")
        yield log, meta, names


def _frame(row, names):
    signals = SIGNALS.unpack(row["signals"])
    result = dict(row)
    del result["signals"]
    result["sim_ms"] = row["step"] * 20
    result["command_valid"] = bool(row["command_valid"])
    result["feedback_valid"] = bool(row["feedback_valid"])
    if result["feedback_valid"] and not all(map(math.isfinite, signals[12:])):
        raise ValueError("invalid feedback")
    result["axes"] = [
        dict(joint=name, target_rad=signals[i] if math.isfinite(signals[i]) else None,
             position_rad=signals[i+12] if result["feedback_valid"] else None,
             velocity_rad_s=signals[i+24] if result["feedback_valid"] else None,
             torque_nm=signals[i+36] if result["feedback_valid"] else None)
        for i, name in enumerate(names)]
    return result


def summary(db, run_id):
    """A report gets one frame and counters, never the full 50 Hz stream."""
    with suppress(*_UNAVAILABLE), _snapshot(db, run_id) as snapshot:
        if not snapshot:
            return None
        log, meta, names = snapshot
        row = log.execute("SELECT * FROM frames WHERE run_id=? ORDER BY step DESC LIMIT 1", (run_id,)).fetchone()
        result = dict(meta)
        del result["joints"]
        return dict(result, source="SIM_GO_RS485", sealed=bool(meta["sealed"]), latest=_frame(row, names))


def page(db, run_id, after=0, limit=50):
    """Exclusive SIM step cursor. A run ID is never used as a filename."""
    if type(after) is not int or not 0 <= after < 2**63 or type(limit) is not int or not 1 <= limit <= 100:
        raise ValueError("INVALID_BLACKBOX_PAGE")
    with suppress(*_UNAVAILABLE), _snapshot(db, run_id) as snapshot:
        if not snapshot:
            return None
        log, _, names = snapshot
        rows = log.execute("SELECT * FROM frames WHERE run_id=? AND step>? ORDER BY step LIMIT ?",
                           (run_id, after, limit+1)).fetchall()
        frames = [_frame(row, names) for row in rows[:limit]]
        return dict(run_id=run_id, frames=frames, next_after=frames[-1]["step"] if len(rows) > limit else None)
