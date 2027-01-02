# SPDX-License-Identifier: Apache-2.0
"""Render a report without sharing the patrol thread, SQLite handle or Python GIL."""
from contextlib import closing
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import sqlite3
import subprocess
import sys


def report_target(key):
    """Only allow a run ID or one bounded SIM cycle under that run."""
    match = isinstance(key, str) and re.fullmatch(r"([a-zA-Z0-9_-]{1,128})(?:/joints/([1-9][0-9]{0,14}))?", key)
    if not match:
        raise ValueError("NO_RUN")
    return match[1], int(match[2]) if match[2] else None


@dataclass(frozen=True)
class ReportSource:
    run_id: str
    path: str
    device: int = 0
    inode: int = 0
    memory: bytes | None = None

    @classmethod
    def capture(cls, patrol, run_id):
        report_target(run_id)
        if patrol.owner is None:
            # Only older, ephemeral fixtures lack a file. Copy the image on
            # the owner thread; the reader still never touches its connection.
            with patrol.lock:
                return cls(run_id, "", memory=patrol.db.serialize())
        info = os.fstat(patrol.owner.fileno())
        return cls(run_id, os.path.abspath(patrol.owner.name), info.st_dev, info.st_ino)

    def render(self):
        # Called only by a request worker. Isolated startup also avoids
        # inheriting the parent's ROS, open database and actuator state.
        try:
            child = subprocess.run(
                [sys.executable, "-IB", __file__, self.run_id, self.path, str(self.device), str(self.inode)],
                input=self.memory or b"", stdout=subprocess.PIPE, timeout=3)
        except (subprocess.TimeoutExpired, OSError) as exc:
            raise TimeoutError("REPORT_UNAVAILABLE") from exc
        if child.returncode == 2:
            raise ValueError("NO_RUN")
        if child.returncode or not child.stdout:
            raise TimeoutError("REPORT_UNAVAILABLE")
        return child.stdout


def main(run_id, path, device, inode):
    # A source checkout and an installed package both supply this module.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from hn_patrol.report import ReportReader

    def validate_file():
        stat = os.stat(path)
        if (stat.st_dev, stat.st_ino) != (int(device), int(inode)):
            raise OSError("report source replaced")

    if path:
        validate_file()
        db = sqlite3.connect(Path(path).as_uri() + "?mode=ro", uri=True, timeout=.5)
    else:
        db = sqlite3.connect(":memory:")
    with closing(db):
        if path:
            validate_file()
        else:
            db.deserialize(sys.stdin.buffer.read())
        db.row_factory = sqlite3.Row
        db.execute("PRAGMA query_only=ON")
        db.execute("BEGIN")  # Pin run, events, route and samples to one WAL snapshot.
        reader = ReportReader(db)
        run_id, step = report_target(run_id)
        result = reader.report(run_id) if step is None else reader.joint_frame(run_id, step)
    encoded = json.dumps(result, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
    sys.stdout.buffer.write(encoded)


if __name__ == "__main__":
    try:
        main(*sys.argv[1:])
    except ValueError as exc:
        sys.exit(2 if str(exc) == "NO_RUN" else 1)
    except (OSError, sqlite3.Error):
        sys.exit(1)
