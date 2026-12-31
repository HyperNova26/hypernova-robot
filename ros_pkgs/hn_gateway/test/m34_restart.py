#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Recover each closed 12-axis SIM database on an isolated copy. Never reopen motion."""
import argparse
from contextlib import closing
import hashlib
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap
from m33_corridor import offline_grid
from sensor_replay import check


def recover(folder):
    directory = folder/"campus_v3"
    campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
    trial = json.loads((folder/"m32.json").read_text())
    runs = [r["run"]["id"] for r in trial["reports"]]
    database = folder/"patrol.db"
    wal = Path(str(database)+"-wal")
    check(database.is_file() and (not wal.exists() or wal.stat().st_size == 0), "uncheckpointed database")
    results = []
    with TemporaryDirectory() as scratch:
        path = shutil.copyfile(database, Path(scratch)/"restore.db")
        grid = offline_grid(campus)
        for i in range(2):
            with closing(Patrol(path, campus, mode="SIM", nav2_costmap=grid, web_nav2=True)) as p:
                check(p.one("PRAGMA integrity_check")["integrity_check"] == "ok" and
                      not p.rows("PRAGMA foreign_key_check"), "corrupt mission store")
                check([x["id"] for x in p.rows("SELECT id FROM runs ORDER BY started_at")] == runs,
                      "wrong run after restart")
                for report in trial["reports"]:
                    restored = p.report(report["run"]["id"])
                    for key in ("visits", "segments", "charges"):
                        check(restored[key] == report[key], "changed mission history")
                    check(restored["events"][:len(report["events"])] == report["events"] and
                          restored["run"]["provenance"] == report["run"]["provenance"], "changed events or build")
                version = p.state["queue_version"]
                # A transport retry may retrieve an old success, never its authorization.
                grants = []
                for req in p.rows("SELECT * FROM requests ORDER BY rowid"):
                    action, params = json.loads(req["body"])
                    if action in ("arm", "return", "enqueue"):
                        check(p.command(req["id"], action, **params) == json.loads(req["result"]),
                              "cached receipt changed")
                        grants.append(req["id"])
                check(len(grants) >= 2, "missing operator commands")
                try:
                    action = "resume" if p.state["item"] else "arm"
                    p.command("old-restart-"+str(i), action, expected_queue_version=version-1)
                except ValueError as exc:
                    check(str(exc) == "QUEUE_VERSION", "wrong rejection")
                else:
                    raise ValueError("stale authorization")
                for connected in (False, True, True):
                    check(p.tick(Observation(*campus.station, connected=connected)) is None,
                          "restart published a goal")
                check(p.state["goal"] is None and p.state["queue_state"] == p.state["phase"] == "HELD"
                      and p.state["reason"] == "RESTART" and p.state["queue_version"] == version and
                      not p.rows("SELECT id FROM queue_items WHERE status='RUNNING'"), "rearmed on restart")
                results.append(dict(version=version, replayed=grants, stale_denied=True, reason="RESTART",
                                    active_goals=0, drive_enabled=False))
    return dict(simulation_only=True, hardware_approved=False, case=trial["case"], run_ids=runs,
                database_sha256=hashlib.sha256(database.read_bytes()).hexdigest(), restarts=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    result = recover(args.folder)
    (args.folder/"restart.json").write_text(json.dumps(result, allow_nan=False, indent=2)+"\n")
    print("PASS M34", result["case"], "SQLite restart twice, no restored grant")
