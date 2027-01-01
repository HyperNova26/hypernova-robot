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


def check_position(p, trial, replayed, iteration):
    """A persisted position receipt can be replayed. A position grant cannot."""
    check(not p.position_current() and not p.state.get("confirmed_position")
          and not p.state.get("detour") and not p.state.get("goal"), "restored position or route approval")
    run = trial["run_id"]
    if trial["case"] == "recover":
        check(not p.state["run_id"] and p.report(run)["run"]["status"] == "SUCCEEDED"
              and replayed == 1, "missing completion or position receipt")
    else:
        check(trial["case"] == "mismatch" and p.state.get("lost") and p.state["run_id"] == run
              and p.report(run)["run"]["status"] == "HELD" and not replayed, "lost position hold")
        try:
            p.command(f"lost-restart-{iteration}", "resume", run_id=run)
        except ValueError as exc:
            check(str(exc) == "LOCALIZATION_LOST", "wrong position rejection")
        else:
            raise ValueError("restarted without position")


def recover(folder, *, m36=False, m42=False):
    directory = folder/"campus_v3"
    campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
    engine = Patrol
    if m42:
        from functools import partial
        from hn_patrol.recovery import RecoveryPatrol
        from m42_plant import ANCHORS
        engine = partial(RecoveryPatrol, anchors=ANCHORS)
    elif m36:
        from hn_patrol.sim_mission import drawn_patrol
        engine = drawn_patrol
    trial = json.loads((folder/("m42.json" if m42 else "m36.json" if m36 else "m32.json")).read_text())
    runs = [r["run"]["id"] for r in trial["reports"]]
    database = folder/"patrol.db"
    wal = Path(str(database)+"-wal")
    check(database.is_file() and (not wal.exists() or wal.stat().st_size == 0), "uncheckpointed database")
    original_sha = hashlib.sha256(database.read_bytes()).hexdigest()
    results = []
    with TemporaryDirectory() as scratch:
        path = shutil.copyfile(database, Path(scratch)/"restore.db")
        grid = offline_grid(campus)
        for i in range(2):
            with closing(engine(path, campus, mode="SIM", nav2_costmap=grid, web_nav2=True)) as p:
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
                check(p.state["reason"] == "RESTART" and not p.state["goal"] and not p.state.get("detour"),
                      "authorization survived restart")
                # A transport retry may retrieve an old success, never its authorization.
                grants = []
                confirmations = 0
                for req in p.rows("SELECT * FROM requests ORDER BY rowid"):
                    action, params = json.loads(req["body"])
                    if action in ("arm", "return", "enqueue", "resume", "confirm_position"):
                        check(p.command(req["id"], action, **params) == json.loads(req["result"]),
                              "cached receipt changed")
                        grants.append(req["id"])
                        confirmations += action == "confirm_position"
                check(len(grants) >= 2, "missing operator commands")
                try:
                    action = "resume" if p.state["item"] else "arm"
                    p.command("old-restart-"+str(i), action, expected_queue_version=version-1)
                except ValueError as exc:
                    check(str(exc) == "QUEUE_VERSION", "wrong rejection")
                else:
                    raise ValueError("stale authorization")
                expected = "RESTART"
                obs = {}
                if m36:
                    expected = {"patrol": "RESTART", "stall": "RESTART", "missing": "REJOIN_REVIEW",
                                "blocked": "INTERVENTION", "return": "INTERVENTION"}[trial["case"]]
                    obs = dict(soc=trial["final"]["soc"])
                xy = trial["final"]["xy"] if m36 else campus.station
                for connected in (False, True, True):
                    check(p.tick(Observation(*xy, connected=connected, **obs)) is None and
                          p.state["goal"] is None and p.state["queue_state"] == p.state["phase"] == "HELD"
                          and not p.rows("SELECT id FROM queue_items WHERE status='RUNNING'"), "rearmed on restart")
                if m42:
                    check_position(p, trial, confirmations, i)
                # An interrupted patrol reviews a new observation while still held.
                # A new proposal or blocked route increments the version once.
                review = p.state.get("detour")
                check(p.state["reason"] == expected and p.state["queue_version"] == version + (expected != "RESTART")
                      and bool(review) == (expected == "REJOIN_REVIEW"), "wrong held state after reconnect")
                if review:
                    check(review["name"] == "W1" and review["index"] == 0 and
                          review["run_id"] == runs[-1], "missing checkpoint skipped on restart")
                results.append(dict(version=p.state["queue_version"], replayed=grants, stale_denied=True,
                                    reason=expected, active_goals=0, drive_enabled=False))
    check(hashlib.sha256(database.read_bytes()).hexdigest() == original_sha, "source database changed")
    return dict(simulation_only=True, hardware_approved=False, case=trial["case"], run_ids=runs,
                database_sha256=original_sha, restarts=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument("--m36", action="store_true")
    profile.add_argument("--m42", action="store_true")
    args = parser.parse_args()
    result = recover(args.folder, m36=args.m36, m42=args.m42)
    (args.folder/"restart.json").write_text(json.dumps(result, allow_nan=False, indent=2)+"\n")
    print("PASS", "M42" if args.m42 else "M36" if args.m36 else "M34", result["case"], "SQLite restart twice, no restored grant")
