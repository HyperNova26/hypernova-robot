# SPDX-License-Identifier: Apache-2.0
"""Server-side MOCK evidence. The durable SQLite commit is the upload acknowledgement boundary."""
from contextlib import closing
import json
import sqlite3

from common import validate_clip


class Archive:
    def __init__(self, path, capacity=256 * 1024 * 1024):
        self.path, self.capacity = path, capacity
        with closing(sqlite3.connect(path)) as db:
            db.execute("""CREATE TABLE IF NOT EXISTS clips(
                id TEXT PRIMARY KEY, store_id TEXT, event_id INTEGER, at REAL,
                metadata TEXT NOT NULL, video BLOB NOT NULL, UNIQUE(store_id, event_id))""")
        path.chmod(0o600)

    def save(self, meta, data):
        validate_clip(meta, data)
        encoded = json.dumps(meta, sort_keys=True, allow_nan=False)
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("BEGIN IMMEDIATE")
            existing = db.execute("SELECT metadata,video FROM clips WHERE id=?", (meta["id"],)).fetchone()
            if existing:
                if existing != (encoded, data):
                    raise FileExistsError("Conflicting clip id")
                return
            count, used = db.execute("SELECT count(*),coalesce(sum(length(video)),0) FROM clips").fetchone()
            if count >= 1000 or used + len(data) > self.capacity:
                raise BufferError("Archive full")
            db.execute("INSERT INTO clips VALUES(?,?,?,?,?,?)",
                       (meta["id"], meta["store_id"], meta["event_id"], meta["at"], encoded, data))

    def list(self):
        with closing(sqlite3.connect(self.path)) as db:
            return [json.loads(meta) for meta, in db.execute(
                "SELECT metadata FROM clips ORDER BY at DESC, event_id DESC")]

    def video(self, clip_id):
        with closing(sqlite3.connect(self.path)) as db:
            row = db.execute("SELECT video,metadata FROM clips WHERE id=?", (clip_id,)).fetchone()
            if not row:
                return None
            data, meta = row
            validate_clip(json.loads(meta), data)
            return data
