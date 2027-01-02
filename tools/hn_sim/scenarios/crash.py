# SPDX-License-Identifier: Apache-2.0
"""Crash a disposable MOCK/SIM writer inside an SQLite transaction, then reopen twice."""
import argparse
from contextlib import closing
import json
import multiprocessing
import os
from pathlib import Path
import sys
import tempfile


PATROL = Path(__file__).resolve().parents[3] / "ros_pkgs/hn_patrol"
sys.path[:0] = [str(PATROL), str(PATROL / "sim")]

from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


CASES = ("driving", "stopping", "position", "handoff")
ABRUPT_EXIT = 75


def _check(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def _open(path, case, boot, now):
    def clock():
        return now

    if case == "position":
        from hn_patrol.recovery import RecoveryPatrol
        from sim_scenarios.recovery_scenario import ANCHORS, campus
        return RecoveryPatrol(path, campus(), anchors=ANCHORS, clock=clock)
    if case == "handoff":
        from hn_patrol.attended import AttendedPatrol
        return AttendedPatrol(path, CampusMap.synthetic(), clock=clock, mcu_boot=boot)
    return Patrol(path, CampusMap.synthetic(), clock=clock)


def _stage(path, case):
    if case == "position":
        # Five independent frames, operator confirmation, no route approval yet.
        from sim_scenarios.recovery_scenario import LostRun, POSE
        lost = LostRun(path)
        review = lost.review()
        p = lost.p
        _check(p.position_current() and p.state["confirmed_position"] and
               review == p.state["detour"]["token"] and not p.state["goal"], "position review")
        return p, lost.goal, POSE, dict(position=p.position.token, review=review)

    p = _open(path, case, 1, 100.)
    sim = Simulator(p)
    sim.seed_demo()
    p.command("enqueue", "enqueue", route_id=1)
    p.command("arm", "arm")
    for _ in range(1000):
        sim.step(.05)
        if p.state["phase"] == "NAV" and any(sim.command) and not p.obs.still and (
                case != "handoff" or p.state["idx"] == 1):
            break
    else:
        raise RuntimeError("no navigation command")
    goal = p.state["goal"]
    if case == "stopping":
        p.command("stop", "stop")
        _check(p.state["phase"] == "STOPPING" and p.state["cancel_reason"] == "STOP"
               and not p.state["goal"] and not p.obs.still, "stop pending feedback")
    if case == "handoff":
        sim.inject("low_battery")
        for _ in range(1000):
            sim.step(.05)
            if p.state["reason"] == "FIELD_HANDOFF":
                break
        _check(p.state["phase"] == "HELD" and p.state["reason"] == "FIELD_HANDOFF"
               and p.state["handoff"]["stage"] == "POWER_CYCLE_REQUIRED"
               and p.state["charge_id"] and not any(sim.command), "manual handoff")
    return p, goal, (sim.x, sim.y, sim.yaw), {}


def _history(p):
    return dict(queue=p.rows("SELECT id,kind,route_id FROM queue_items ORDER BY id"),
                visits=p.rows("SELECT * FROM visits ORDER BY idx"),
                receipts=p.rows("SELECT * FROM requests ORDER BY id"),
                intents=p.rows("SELECT id,kind,detail FROM events WHERE kind IN ('GOAL','QUEUED','REQUEST') ORDER BY id"))


def _interrupt(path, case):
    """Only called in a fresh child. Bypass cleanup while the real writer is live."""
    path.touch(exist_ok=False)
    p, g, pose, proof = _stage(path, case)
    # Keep a committed queued job in the WAL, followed by dirty frames of the
    # next enqueue. This exercises recovery of both sides of the commit boundary.
    p.db.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchall()
    pending = p.command("later", "enqueue", route_id=1)["item_id"]
    s = p.state
    before = dict(phase=s["phase"], version=s["queue_version"], pose=pose, now=p.clock(),
                  goal=[g["id"], g["run_id"], g["attempt"]], charge=s["charge_id"],
                  history=_history(p), pending=pending, item=s["item"],
                  committed_bytes=Path(str(path) + "-wal").stat().st_size, **proof)

    def interrupt():
        if p.db.in_transaction and p.one("SELECT id FROM requests WHERE id='interrupted'"):
            path.with_suffix(".json").write_text(json.dumps(before))
            os._exit(ABRUPT_EXIT)
        raise RuntimeError("missing uncommitted request")

    # The queue, event, receipt and machine write must all roll back together.
    p.db.create_function("interrupt_writer", 0, interrupt)
    p.db.executescript("""
        PRAGMA cache_size=1;
        CREATE TEMP TRIGGER interrupt_writer AFTER UPDATE OF state ON machine
        BEGIN SELECT interrupt_writer(); END;
    """)
    p.command("interrupted", "enqueue", route_id=1)
    raise RuntimeError("writer did not crash")


def _refused(p, request, action, error, **args):
    try:
        p.command(request, action, **args)
    except ValueError as exc:
        _check(str(exc) == error, f"{action}: {exc}")
        return
    raise RuntimeError(f"{action} accepted")


def _recover(p, case, before, boot):
    _check(p.one("PRAGMA journal_mode")["journal_mode"] == "wal" and
           p.one("PRAGMA integrity_check")["integrity_check"] == "ok" and
           not p.rows("PRAGMA foreign_key_check"), "database integrity")
    phase = "STOPPING" if case == "stopping" else "HELD"
    restored = int(p.state["goal"] is not None)
    _check(p.state["phase"] == phase and p.state["queue_state"] == "HELD" and
           p.state["reason"] == "RESTART" and not restored and p.state["item"] == before["item"]
           and p.state["run_id"] == before["goal"][1], "unsafe restart")
    _check(_history(p) == before["history"], "partial transaction or lost history")
    stale = p.arrive(*before["goal"])
    _check(stale is False, "stale arrival")
    state = json.dumps(p.state, sort_keys=True)
    _check(p.command("arm", "arm") == {"ok": True}, "missing arm receipt")
    _refused(p, "arm", "resume", "REQUEST_CONFLICT")
    _refused(p, "stale", "resume", "QUEUE_VERSION", expected_queue_version=before["version"])
    if case == "position":
        token = before["position"]
        _check(p.command("confirm", "confirm_position", token=token) == {"ok": True}, "receipt")
        _refused(p, "confirm-again", "confirm_position", "POSITION_CHANGED", token=token)
        _refused(p, "resume", "resume", "LOCALIZATION_LOST", detour_token=before["review"])
        _check(p.state["lost"] and not p.position_current() and not p.state.get("confirmed_position")
               and not p.state.get("detour"), "stale position approval")
    _check(state == json.dumps(p.state, sort_keys=True), "receipt reapplied")

    pose = before["pose"]
    if case == "stopping":
        for obs in (Observation(*pose, stopped=False, speed=.3), Observation(*pose, connected=False)):
            _check(not p.tick(obs) and p.state["phase"] == "STOPPING" and p.state.get("cancel_reason"),
                   "stopped without feedback")
        _refused(p, "resume", "resume", "STOPPING")
    if case != "stopping" or boot == 3:
        _check(not p.tick(Observation(*pose, control="IDLE")), "unrequested goal")
        if case == "stopping":
            _check(p.one("SELECT status FROM runs")["status"] == "CANCELED"
                   and len(p.rows("SELECT id FROM events WHERE kind='FINISHED'")) == 1, "stop not finalized")
        if case == "handoff":
            _check(p.state["charge_id"] == before["charge"] and
                   p.state["handoff"]["stage"] == "FIELD_REQUIRED" and
                   not p.one("SELECT item_id FROM charges WHERE separated_at IS NOT NULL"),
                   "unwitnessed charge completion")
            _refused(p, "resume", "resume", "FIELD_REQUIRED")
    if p.mode == "MOCK":
        sim = Simulator(p)
        sim.x, sim.y, sim.yaw = pose
        waiting = case == "stopping" and boot == 2
        if waiting:
            sim.speed, sim.rest = .3, 0.
        for _ in range(4 if waiting else 10):
            sim.step(.05)
            _check(not any(sim.command), "motion replay")

    _check(not p.state["goal"] and p.state["queue_state"] == "HELD" and
           not p.one("SELECT id FROM queue_items WHERE status='RUNNING'") and
           p.one("SELECT status FROM queue_items WHERE id=?", before["pending"])["status"] == "PENDING"
           and _history(p) == before["history"], "replayed intent or modified queue")
    return dict(boot=boot, phase=p.state["phase"], queue=p.state["queue_state"],
                integrity="ok", old_goal_rejected=not stale, restored_goals=restored,
                receipt_reapplied=False)


def _child(target, args, expected_exit):
    child = multiprocessing.get_context("spawn").Process(target=target, args=args)
    child.start()
    try:
        child.join(30)
        _check(not child.is_alive(), f"{target.__name__} timed out")
        _check(child.exitcode == expected_exit, f"{target.__name__} exited {child.exitcode}")
        return child.exitcode
    finally:
        if child.is_alive():
            child.kill()
            child.join()
        child.close()


def _first_boot(path, case, before):
    with closing(_open(path, case, 2, before["now"] + 2)) as p:
        result = _recover(p, case, before, 2)
    if case == "handoff":
        try:
            with closing(Patrol(path, CampusMap.synthetic())):
                raise RuntimeError("automatic docking writer took over attended charge")
        except ValueError as exc:
            _check(str(exc) == "WRONG_ENVIRONMENT", "unexpected profile failure")
    path.with_suffix(".restart").write_text(json.dumps(result))


def run_case(case):
    _check(__debug__ and case in CASES, "expected known scenario and Python assertions enabled")
    with tempfile.TemporaryDirectory(prefix="hn-m48-") as directory:
        path = Path(directory) / "patrol.db"
        exit_code = _child(_interrupt, (path, case), ABRUPT_EXIT)
        before = json.loads(path.with_suffix(".json").read_text())
        wal_bytes = Path(str(path) + "-wal").stat().st_size
        _check(wal_bytes > before["committed_bytes"] > 32, "missing committed or dirty WAL frames")
        # Each boot has its own Python process, SQLite connection and caches.
        _child(_first_boot, (path, case, before), 0)
        first = json.loads(path.with_suffix(".restart").read_text())
        with closing(_open(path, case, 3, before["now"] + 3)) as p:
            second = _recover(p, case, before, 3)
        return dict(phase=before["phase"], wal_bytes=wal_bytes, exit_code=exit_code,
                    uncommitted_bytes=wal_bytes - before["committed_bytes"],
                    rolled_back=True, restarts=[first, second])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.exists():
        parser.error("output already exists")
    cases = {case: run_case(case) for case in CASES}
    restarts = [r for case in cases.values() for r in case["restarts"]]
    result = dict(simulation_only=True, hardware_approved=False, restart_allowed=False,
                  checks_passed=True, drive_enabled=False, crashes=len(cases), restarts=len(restarts),
                  stale_goals_accepted=sum(not r["old_goal_rejected"] for r in restarts),
                  restored_goals=sum(r["restored_goals"] for r in restarts), cases=cases)
    with args.out.open("x") as output:
        json.dump(result, output, indent=2, allow_nan=False)
        output.write("\n")


if __name__ == "__main__":
    main()
