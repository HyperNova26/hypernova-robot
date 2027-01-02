# SPDX-License-Identifier: Apache-2.0
"""Read bounded, mission-scoped snapshots independently of patrol control."""
from contextlib import closing, contextmanager, suppress
import json
import math
from pathlib import Path
import sqlite3
import struct


# On-disk layout, in slot order within each vector: GO target, IF-12 q, dq, tau.
AXIS_COUNT = 12
STEP_MS = 20
SIGNALS = struct.Struct(f"<{4 * AXIS_COUNT}d")
_NO_FEEDBACK = (0.,) * AXIS_COUNT
# Optional sidecar I/O must not make the rest of a mission report unavailable.
_UNAVAILABLE = (OSError, sqlite3.Error, ValueError, struct.error, TypeError, IndexError)


def path_for(database):
    return Path(str(database) + ".joints.sqlite3")


def validate_names(names):
    if (not isinstance(names, (list, tuple)) or len(names) != AXIS_COUNT
            or not all(isinstance(name, str) and name for name in names) or len(set(names)) != AXIS_COUNT):
        raise ValueError("invalid axis names")


def pack_signals(target, feedback):
    """Invalid feedback has fixed-width padding. Only feedback_valid makes it observable."""
    observed = (feedback.q, feedback.dq, feedback.tau) if feedback is not None else (_NO_FEEDBACK,) * 3
    if any(len(vector) != AXIS_COUNT for vector in (target, *observed)):
        raise ValueError("invalid joint vector length")
    q, dq, tau = observed
    return SIGNALS.pack(*target, *q, *dq, *tau)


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
        validate_names(names)
        counters = dict(meta)
        del counters["joints"]
        counters.update(source="SIM_GO_RS485", sealed=bool(meta["sealed"]))
        yield log, counters, names


def _frame(row, names):
    signals = SIGNALS.unpack(row["signals"])
    target, q, dq, tau = (signals[i:i+AXIS_COUNT] for i in range(0, len(signals), AXIS_COUNT))
    result = dict(row)
    del result["signals"]
    result["sim_ms"] = row["step"] * STEP_MS
    result["command_valid"] = bool(row["command_valid"])
    result["feedback_valid"] = bool(row["feedback_valid"])
    if not result["feedback_valid"]:
        q = dq = tau = (None,) * AXIS_COUNT
    elif not all(map(math.isfinite, signals[AXIS_COUNT:])):
        raise ValueError("invalid feedback")
    result["axes"] = [
        dict(joint=name, target_rad=target[i] if math.isfinite(target[i]) else None,
             position_rad=q[i], velocity_rad_s=dq[i], torque_nm=tau[i])
        for i, name in enumerate(names)]
    return result


def summary(db, run_id):
    """A report gets one frame and counters, never the full 50 Hz stream."""
    with suppress(*_UNAVAILABLE), _snapshot(db, run_id) as snapshot:
        if not snapshot:
            return None
        log, meta, names = snapshot
        row = log.execute("SELECT * FROM frames WHERE run_id=? ORDER BY step DESC LIMIT 1", (run_id,)).fetchone()
        return dict(meta, latest=_frame(row, names)) if row else None


def frame_at(db, run_id, step):
    """An exact SIM step or None. A later sample must not cover a gap."""
    if type(step) is not int or not 1 <= step < 2**63:
        raise ValueError("INVALID_BLACKBOX_PAGE")
    with suppress(*_UNAVAILABLE), _snapshot(db, run_id) as snapshot:
        if not snapshot:
            return None
        log, _, names = snapshot
        row = log.execute("SELECT * FROM frames WHERE run_id=? AND step=?", (run_id, step)).fetchone()
        return _frame(row, names) if row else None


@contextmanager
def history(db, run_id):
    """Strict offline replay. Stream counters and rows from a single read transaction."""
    with _snapshot(db, run_id) as snapshot:
        if not snapshot:
            raise ValueError("missing joint log")
        log, meta, names = snapshot
        rows = log.execute("SELECT * FROM frames WHERE run_id=? ORDER BY step", (run_id,))
        yield meta, (_frame(row, names) for row in rows)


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
