# SPDX-License-Identifier: Apache-2.0
"""Build a single consistent report through a caller-supplied read transaction."""
import json
import math

from . import blackbox
from .handoff import unfinished
from .queue import decode_route, require
from .store import Reader


def length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


class ReportReader(Reader):
    def joint_frame(self, run_id, step):
        """Return only the requested cycle. A later sample must not cover a gap."""
        require(self.one("SELECT id FROM runs WHERE id=?", run_id), "NO_RUN")
        window = blackbox.page(self.db, run_id, after=step-1, limit=1)
        frames = window and window["frames"]
        frame = frames[0] if frames and frames[0]["step"] == step else None
        return dict(run=dict(id=run_id), step=step, frame=frame)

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
        result["blackbox"] = blackbox.summary(self.db, run_id)
        return result
