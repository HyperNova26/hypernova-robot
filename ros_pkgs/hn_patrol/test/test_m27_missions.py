# SPDX-License-Identifier: Apache-2.0
"""M27 mission acceptance through the single-writer engine and MOCK kinematics."""
from contextlib import closing
from datetime import datetime
import json
import os
from pathlib import Path
from shutil import copyfile

from PIL import Image
import pytest
import yaml

from hn_patrol.energy import Energy
from hn_patrol.engine import Observation, Patrol
from hn_patrol.queue import KST
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


def approved(p, name, distance, **params):
    route = p.command("save-" + name, "save", name=name, points=[[distance, 0]], **params)
    p.command("approve-" + name, "approve", **route)
    return route["route_id"]


def test_f03_v3_mask_revision_blocks_departure(tmp_path):
    source = Path(os.environ.get("HN_DATA_DIR", Path.home() / "hypernova-data")) / "nav2_v3"
    if not source.is_dir():
        pytest.skip("optional PAIR360 v3 data bundle is not installed")
    for name in ("map.yaml", "map.png", "keepout_mask.yaml"):
        copyfile(source / name, tmp_path / name)
    with pytest.raises(ValueError, match="keepout_mask.png"):
        CampusMap.load(tmp_path)
    mask = tmp_path / "keepout_mask.png"
    copyfile(source / mask.name, mask)
    meta = tmp_path / "keepout_mask.yaml"
    original = meta.read_bytes()
    spec = yaml.safe_load(original)
    spec["origin"][0] += .1
    meta.write_text(yaml.safe_dump(spec))
    with pytest.raises(ValueError, match="mismatched"):
        CampusMap.load(tmp_path)
    meta.write_bytes(original)
    before = CampusMap.load(tmp_path)
    assert before.metadata()["station"] == [-48.46, 119.61]
    with closing(Patrol(tmp_path / "queue.db", before)) as p:
        points = before.demo_points()[0]
        route = p.command("save", "save", name="v3", points=points)
        p.command("approve", "approve", **route)
        p.command("next", "enqueue", route_id=route["route_id"])
    w1 = [points[0]["x"], points[0]["y"]]
    with Image.open(mask) as image:
        image.putpixel(before.world_to_pixel(w1), 0)
        image.save(mask)
    after = CampusMap.load(tmp_path)
    assert before.version != after.version and before.free(*w1) and not after.free(*w1)
    with closing(Patrol(tmp_path / "queue.db", after)) as p:
        assert not p.snapshot()["routes"][0]["approved"]
        p.command("arm", "arm")
        assert p.tick(Observation(*after.station)) is None
        assert p.state["reason"] == "MAP_CHANGED" and not p.snapshot()["runs"]


def test_f04_route_round_trip(tmp_path):
    db = tmp_path / "drawn.db"
    points = [dict(name="gate", x=1, y=0, required=False, original=[[.4, .1]]),
              dict(name="lamp", x=2, y=0, yaw=1.2, inspect=True, original=[[1.6, -.25]])]
    with closing(Patrol(db, CampusMap.synthetic())) as p:
        route = p.command("save", "save", name="patrol", points=points, home=dict(x=0, y=1, yaw=-1.))
        p.command("approve", "approve", **route)
        saved, = p.snapshot()["routes"]
    with closing(Patrol(db, CampusMap.synthetic())) as p:
        loaded, = p.snapshot()["routes"]
        assert saved == loaded and loaded["approved"]
        gate, lamp, home = loaded["segments"]
        assert gate["original"] == gate["path"] == [[0, 0], [.4, .1], [1, 0]]
        assert lamp["original"] == lamp["path"] == [[1, 0], [1.6, -.25], [2, 0]]
        assert not gate["required"] and lamp["required"] and lamp["inspect"] and lamp["yaw"] == 1.2
        assert home["yaw"] == -1. and home["path"][-1] == [0, 1]
        assert loaded["access"] == [[0, 1], [0, 0]]
        p.command("enqueue", "enqueue", route_id=route["route_id"])
        p.command("arm", "arm")
        Simulator(p).step(40)
        run, = p.snapshot()["runs"]
        report = p.report(run["id"])
        assert report["segments"] == saved["segments"] and run["status"] == "SUCCEEDED"
        assert [(v["name"], v["result"]) for v in report["visits"]] == [
            ("gate", "ARRIVED"), ("lamp", "NORMAL"), ("HOME", "ARRIVED")]


def test_f05_local_repair_and_approval():
    with closing(Patrol(":memory:", CampusMap.synthetic())) as p:
        # Only the middle of the W1–W2 line crosses the synthetic wall.
        original = [[2, 0], [2.5, 0], [4, 0], [5.5, 0], [6, 0]]
        saved = p.command("save", "save", name="wall",
                          points=[[2, 0], dict(x=6, y=0, original=original, inspect=True)])
        first, second, _ = p.snapshot()["routes"][0]["segments"]
        assert not first["corrected"] and second["original"] == original
        path = second["path"]
        assert second["correction_reason"] == "UNSAFE_ROAD" and [4, 0] not in path
        assert path[:2] == original[:2] and path[-2:] == original[-2:]
        assert all(p.map._clear(a, b) for a, b in zip(path, path[1:]))
        with pytest.raises(ValueError, match="APPROVAL_REQUIRED"):
            p.command("enqueue", "enqueue", route_id=saved["route_id"])
        assert not p.snapshot()["queue"]
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        Simulator(p).step(60)
        run, = p.snapshot()["runs"]
        report = p.report(run["id"])
        goals = [e["detail"]["goal"] for e in report["events"] if e["kind"] == "GOAL"]
        assert run["status"] == "SUCCEEDED" and not report["missed"]
        assert [g["name"] for g in goals] == ["W1", "W2", "HOME"]
        assert goals[1]["path"][1:] == path[1:]


def test_f05_required_visit_missing():
    for reused in (False, True):
        with closing(Patrol(":memory:", CampusMap.synthetic())) as p:
            sim = Simulator(p)
            sim.seed_demo()
            p.command("arm", "arm")
            if reused:
                p.command("first", "enqueue", route_id=1)
                sim.step(20)
                assert p.snapshot()["runs"][0]["status"] == "SUCCEEDED"
            p.command("next", "enqueue", route_id=1)
            # Simulate loss of a required visit in storage after approval.
            first, missing, home = p.snapshot()["routes"][0]["segments"]
            assert missing["required"] and missing["name"] == "W2"
            with p.transaction():
                p.write("UPDATE routes SET segments=? WHERE id=1", json.dumps([first, home]))
            sim.step(.1)
            run = p.snapshot()["runs"][0]
            assert run["status"] == "HELD" and run["reason"] == "APPROVAL_TOKEN"
            assert not any(sim.command) and not p.state["goal"]
            assert not any(e["kind"] == "GOAL" for e in p.report(run["id"])["events"])


def test_f05_approval_change_while_moving():
    for field, value in (("access", "[[0,0],[1,0]]"), ("revision", 2), ("token", "stale"),
                         ("access", None), ("segments", "bad")):
        with closing(Patrol(":memory:", CampusMap.synthetic())) as p:
            sim = Simulator(p)
            route = approved(p, "patrol", 1.)
            other = approved(p, "other", 2.)
            p.command("enqueue", "enqueue", route_id=route)
            p.command("arm", "arm")
            sim.step(.2)
            goal = p.state["goal"]
            assert goal and sim.speed > 0
            with p.transaction():
                p.write(f"UPDATE routes SET {field}=? WHERE id=?", value, route)
            sim.step(.1)
            assert p.state["phase"] == "HELD" and p.state["reason"] == "APPROVAL_TOKEN"
            state = p.snapshot()
            assert state["reason"] == "APPROVAL_TOKEN" and state["queue"][0]["route_id"] == route
            assert [r["id"] for r in state["routes"]] == [other]
            assert not p.state["goal"] and not any(sim.command)
            assert not p.arrive(goal["id"], goal["run_id"], goal["attempt"])
            sim.step(1.)
            with pytest.raises(ValueError, match="APPROVAL_TOKEN"):
                p.command("resume", "resume")
            report = p.report(goal["run_id"])
            revoked, = [e["detail"] for e in report["events"] if e["kind"] == "REVOKE"]
            assert revoked == dict(goal_id=goal["id"], reason="APPROVAL_TOKEN")
            assert not report["visits"] and report["run"]["status"] == "HELD"


def test_f06_revision_history(tmp_path):
    db = tmp_path / "missions.db"
    with closing(Patrol(db, CampusMap.synthetic())) as p:
        sim = Simulator(p)
        route = approved(p, "first", .5)
        other = approved(p, "other", 1.)
        p.command("arm", "arm")
        for name in ("one", "two"):
            p.command(name, "enqueue", route_id=route)
        sim.step(30)
        pending = p.command("obsolete", "enqueue", route_id=route)
        updated = approved(p, "edited", 1.5, route_id=route)
        item = p.one("SELECT * FROM queue_items WHERE id=?", pending["item_id"])
        assert item["status"] == "CANCELED" and item["reason"] == "SUPERSEDED"
        p.command("three", "enqueue", route_id=updated)
        sim.step(20)
        reports = [p.report(run["id"]) for run in reversed(p.snapshot()["runs"])]
        assert [(r["revision"], r["segments"][0]["x"]) for r in reports] == [(1, .5), (1, .5), (2, 1.5)]
        assert all(r["run"]["status"] == "SUCCEEDED" for r in reports)
        p.command("delete", "delete", route_id=updated)
        assert [r["id"] for r in p.snapshot()["routes"]] == [other]
        for old in (route, updated):
            with pytest.raises(ValueError, match="ROUTE_REVISION"):
                p.command("retired", "enqueue", route_id=old)
    with closing(Patrol(db, CampusMap.synthetic())) as p:
        assert [p.report(r["run"]["id"]) for r in reports] == reports


def test_f07_mixed_queue_across_midnight():
    # Saturday 00:00 in Korea is still Friday in UTC.
    start = datetime(2027, 1, 1, 23, 59, 58, tzinfo=KST).timestamp()
    with closing(Patrol(":memory:", CampusMap.synthetic(), clock=lambda: start)) as p:
        sim = Simulator(p)
        short = approved(p, "short", .5)
        long = approved(p, "long", 1.)
        later = p.command("future", "enqueue", route_id=long, scheduled_at=start + 90)
        a = p.command("a", "enqueue", route_id=short)
        b = p.command("b", "enqueue", route_id=long)
        p.command("order", "reorder", ids=[v["item_id"] for v in (later, b, a)])
        daily = p.command("daily", "schedule", route_id=short, scheduled_at=start+2, weekdays=list(range(7)))
        weekly = p.command("weekly", "schedule", route_id=long, scheduled_at=start+2, weekdays=[5])
        p.command("arm", "arm")
        sim.step(2.2)
        assert p.state["item"] == b["item_id"]
        assert [s["scheduled_at"] for s in p.snapshot()["schedules"]] == [
            start+2+86400, start+2+7*86400]
        p.command("cancel-weekly", "unschedule", **weekly)
        sim.step(.2, connected=False)
        sim.step(1.)
        assert p.command("b", "enqueue", route_id=long) == b
        assert p.state["reason"] == "DISCONNECTED" and not any(sim.command)
        p.command("confirm", "resume")
        sim.step(50)
        assert p.state["reason"] == "SCHEDULED" and p.state["goal"] is None
        assert [r["id"] for r in p.pending(sim.now)] == [later["item_id"]]
        sim.step(50)
        rows = p.rows("""SELECT r.*,q.schedule_id,q.scheduled_at FROM runs r
                         JOIN queue_items q ON r.item_id=q.id ORDER BY r.started_at""")
        assert [r["item_id"] for r in rows[:2]] == [b["item_id"], a["item_id"]]
        assert len(rows) == 4 and rows[2]["schedule_id"] == daily["schedule_id"]
        assert rows[3]["item_id"] == later["item_id"] and rows[0]["attempt"] == 2
        assert all(r["status"] == "SUCCEEDED" and r["started_at"] >= r["scheduled_at"] for r in rows)
        assert all(prev["ended_at"] <= nxt["started_at"] for prev, nxt in zip(rows, rows[1:]))
        canceled, = p.rows("SELECT * FROM queue_items WHERE status='CANCELED'")
        assert canceled["schedule_id"] == weekly["schedule_id"] and canceled["reason"] == "UNSCHEDULED"


def queued_pair(p):
    for label, distance in (("short", .5), ("long", 1.)):
        p.command(label, "enqueue", route_id=approved(p, label, distance))
    p.command("arm", "arm")


def test_f12_mock_precharge():
    # The short job consumes 25 points. The long one needs 50 plus 10 reserve.
    for start, expected in ((.85, 0), (.84, 1)):
        with closing(Patrol(":memory:", CampusMap.synthetic(), energy=Energy(per_m=.25))) as p:
            sim = Simulator(p)
            sim.soc = start
            queued_pair(p)
            sim.step(30)
            second, first = p.snapshot()["runs"]
            assert first["status"] == second["status"] == "SUCCEEDED"
            assert first["ended_at"] <= second["started_at"] and not p.report(first["id"])["charges"]
            report = p.report(second["id"])
            assert second["initial_soc"] == pytest.approx(start - .25)
            assert len(report["charges"]) == expected and second["final_soc"] >= .10 - 1e-12
            if expected:
                charge, = report["charges"]
                assert charge["kind"] == "PRE" and charge["required_soc"] == pytest.approx(.60)
                goal = next(e for e in report["events"] if e["kind"] == "GOAL")
                assert charge["started_at"] <= charge["ended_at"] <= charge["separated_at"] < goal["at"]


def test_f12_mock_dock_failure():
    with closing(Patrol(":memory:", CampusMap.synthetic(), energy=Energy(per_m=.25))) as p:
        sim = Simulator(p)
        sim.soc = .34
        sim.inject("dock_failure")
        queued_pair(p)
        sim.step(8.)
        sim.inject("clear")
        sim.step(2.)
        charge, original, later = p.snapshot()["queue"]
        assert charge["kind"] == "CHARGE" and charge["parent_id"] == original["id"]
        assert original["status"] == charge["status"] == "HELD" and later["status"] == "PENDING"
        assert p.state["reason"] == "DOCK_TIMEOUT" and not any(sim.command)
        run, = p.snapshot()["runs"]
        record, = p.report(run["id"])["charges"]
        assert record["docked_at"] is None and record["started_at"] is None
        assert not any(e["kind"] == "GOAL" for e in p.events())


def test_f12_sim_reserve_and_approach_failure():
    # Isolate the SIM mission layer with synthetic observations and goal responses.
    for soc in (.14, .16):
        with closing(Patrol(":memory:", CampusMap.synthetic(), mode="SIM", energy=Energy(per_m=.1))) as p:
            p.command("patrol", "enqueue", route_id=approved(p, "patrol", 1.))
            p.command("later", "enqueue", route_id=approved(p, "later", 1.5))
            p.command("arm", "arm")
            first = p.tick(Observation(0., 0., soc=.30))
            assert first["kind"] == "PATROL"
            here = Observation(.5, 0., soc=soc)
            # A return costs 5 points. A 14% pack cannot preserve the reserve.
            assert p.tick(here) is None
            if soc == .14:
                assert p.state["reason"] == "INTERVENTION" and not p.state["charge_id"]
            else:
                charger = p.tick(here)
                assert charger["kind"] == "CHARGE" and charger["name"] == "CHARGER"
                assert not p.arrive(first["id"], first["run_id"], first["attempt"])
                assert p.arrive(charger["id"], charger["run_id"], charger["attempt"], success=False)
                assert p.state["reason"] == "NAV_FAILED" and p.state["charge_id"]
            assert p.tick(here) is None and p.state["queue_state"] == "HELD"
            assert len(p.snapshot()["runs"]) == 1 and p.pending(p.clock())[0]["name"] == "later"


@pytest.mark.parametrize("mode", ["MOCK", "SIM"])
def test_f18_frozen_revision_and_missing_evidence(tmp_path, mode):
    db = tmp_path / "snapshot.db"
    with closing(Patrol(db, CampusMap.synthetic(), mode=mode)) as p:
        saved = p.command("save", "save", name="loop", points=[[1., 0.], [2., 0.]])
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        p.tick(Observation(0., 0.))
        run = p.state["run_id"]
        p.command("cancel", "cancel")
        p.tick(Observation(0., 0.))
        before = p.report(run)
        assert before["route_evidence"] == "SNAPSHOT" and before["missed"] == ["W1", "W2", "HOME"]
        with p.transaction():
            p.write("UPDATE routes SET revision=99,segments='[]',access='[]'")
    with closing(Patrol(db, CampusMap.synthetic(), mode=mode)) as p:
        assert p.report(run) == before
        with p.transaction():
            p.write("UPDATE run_routes SET segments='[]' WHERE run_id=?", run)
        invalid = p.report(run)
        assert invalid["route_evidence"] == "INVALID" and invalid["missed"] is None
        assert not invalid["segments"] and invalid["revision"] is None
        with p.transaction():
            p.write("DELETE FROM run_routes WHERE run_id=?", run)
        missing = p.report(run)
        assert missing["route_evidence"] == "MISSING" and missing["missed"] is None
        for damaged in (None, [], dict(before["events"][0]["detail"], item_id=-1),
                        dict(before["events"][0]["detail"], snapshot=False)):
            with p.transaction():
                p.write("UPDATE events SET detail=? WHERE kind='SELECTED'", json.dumps(damaged))
            report = p.report(run)
            assert report["route_evidence"] == "INVALID" and report["missed"] is None


def test_f18_legacy_route_must_match_recorded_selection():
    with closing(Patrol(":memory:", CampusMap.synthetic())) as p:
        sim = Simulator(p)
        sim.seed_demo()
        p.command("next", "enqueue", route_id=1)
        p.command("arm", "arm")
        sim.step(20)
        run = p.snapshot()["runs"][0]["id"]
        report = p.report(run)
        assert report["run"]["status"] == "SUCCEEDED"
        selection = report["events"][0]["detail"]
        assert selection.pop("snapshot")
        with p.transaction():
            p.write("DELETE FROM run_routes")
            p.write("UPDATE events SET detail=? WHERE kind='SELECTED'", json.dumps(selection))
        assert p.report(run) == dict(report, route_evidence="LEGACY")
        with p.transaction():
            p.write("UPDATE routes SET segments=? WHERE id=1", json.dumps(report["segments"][1:]))
        assert p.report(run)["route_evidence"] == "INVALID"
        assert p.report(run)["missed"] is None


def test_f05_sim_invalid_approval_and_reuse():
    with closing(Patrol(":memory:", CampusMap.synthetic(), mode="SIM")) as p:
        saved = p.command("save", "save", name="route", points=[[1., 0.], [2., 0.]])
        original = p.one("SELECT * FROM routes")
        with p.transaction():
            p.write("UPDATE routes SET access=NULL")
        with pytest.raises(ValueError, match="APPROVAL_TOKEN"):
            p.command("bad", "approve", **saved)
        with p.transaction():
            p.write("UPDATE routes SET access=?", original["access"])
        p.command("approve", "approve", **saved)
        p.command("item", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        g = p.tick(Observation(0., 0.))
        assert g["name"] == "W1"
        with p.transaction():
            p.write("UPDATE routes SET segments='[]'")
        assert not p.tick(Observation(0., 0.)) and p.state["reason"] == "APPROVAL_TOKEN"
        assert p.report(g["run_id"])["missed"] == ["W1", "W2", "HOME"]


def test_f06_sim_scheduled_revision_history(tmp_path):
    """SIM mission engine with injected arrivals and observations, across two restarts."""
    db = tmp_path / "scheduled.db"
    now = datetime(2027, 1, 1, 23, 59, 58, tzinfo=KST).timestamp()
    due = now + 2
    points = [dict(name="gate", x=1, y=0, required=False, original=[[.4, .1]]),
              dict(name="lamp", x=2, y=0, yaw=1.2, inspect=True, original=[[1.6, -.25]])]
    home = dict(x=0, y=1, yaw=-1.)
    with closing(Patrol(db, CampusMap.synthetic(), mode="SIM", clock=lambda: now)) as p:
        saved = p.command("draw", "save", name="night", points=points, home=home)
        rid = saved["route_id"]
        p.command("approve", "approve", **saved)
        original, = p.snapshot()["routes"]
        weekly = p.command("weekly", "schedule", route_id=rid, weekdays=[5], scheduled_at=due)
        daily = p.command("daily", "schedule", route_id=rid, weekdays=list(range(7)), scheduled_at=due)
        first = p.command("one", "enqueue", route_id=rid)
        second = p.command("two", "enqueue", route_id=rid)
        p.command("move", "reorder", ids=[second["item_id"], first["item_id"]])
        p.command("arm", "arm")

    pose = Observation(0., 0.)
    with closing(Patrol(db, CampusMap.synthetic(), mode="SIM", clock=lambda: now)) as p:
        assert p.tick(pose) is None and p.state["reason"] == "RESTART"
        assert p.command("two", "enqueue", route_id=rid) == second
        assert p.snapshot()["routes"] == [original]
        gate, lamp, end = original["segments"]
        assert not gate["required"] and gate["original"] == gate["path"] == [[0, 0], [.4, .1], [1, 0]]
        assert lamp["required"] and lamp["inspect"] and lamp["yaw"] == 1.2
        assert lamp["original"] == lamp["path"] == [[1, 0], [1.6, -.25], [2, 0]]
        assert end["path"][-1] == [0, 1] and end["yaw"] == -1. and original["access"] == [[0, 1], [0, 0]]
        p.command("confirm", "arm")

        def complete(route):
            nonlocal now, pose
            for segment in route["segments"]:
                goal = p.tick(pose)
                assert goal["name"] == segment["name"] and goal["yaw"] == segment["yaw"]
                if goal["name"] == "gate" and pose.y == 1.:
                    assert goal["path"][:2] == original["access"]
                now += 1
                assert p.arrive(goal["id"], goal["run_id"], goal["attempt"])
                pose = Observation(goal["x"], goal["y"], yaw=goal["yaw"] or 0.)
                assert p.tick(pose) is None
                if segment["inspect"]:
                    assert p.inspect("NORMAL", "sim://" + goal["id"], run_id=goal["run_id"],
                                     attempt=goal["attempt"], goal_id=goal["id"], captured_at=now)
            report = p.report(goal["run_id"])
            assert report["run"]["status"] == "SUCCEEDED" and report["route_evidence"] == "SNAPSHOT"
            assert report["segments"] == route["segments"] and not report["missed"]
            return report

        reports = [complete(original)]
        assert reports[0]["run"]["item_id"] == second["item_id"]
        pending, *scheduled = p.pending(now)
        assert pending["id"] == first["item_id"] and len(scheduled) == 2
        assert {item["schedule_id"] for item in scheduled} == {weekly["schedule_id"], daily["schedule_id"]}
        p.command("cancel-weekly", "unschedule", **weekly)
        _, remaining = p.pending(now)
        assert remaining["schedule_id"] == daily["schedule_id"] and remaining["scheduled_at"] == due
        reports.extend([complete(original), complete(original)])
        assert reports[1]["run"]["item_id"] == first["item_id"]
        assert reports[2]["run"]["item_id"] == remaining["id"] and reports[2]["run"]["started_at"] >= due
        assert p.tick(pose) is None and not p.pending(now)
        edited = p.command("edit", "save", name="night-2", route_id=rid,
                           points=[points[0], dict(points[1], yaw=-.6)], home=home)
        assert not p.snapshot()["schedules"]
        with pytest.raises(ValueError, match="APPROVAL_REQUIRED"):
            p.command("unapproved", "enqueue", route_id=edited["route_id"])
        p.command("accept-edit", "approve", **edited)
        p.command("new", "enqueue", route_id=edited["route_id"])
        reports.append(complete(p.snapshot()["routes"][0]))
        p.command("delete", "delete", route_id=edited["route_id"])
    with closing(Patrol(db, CampusMap.synthetic(), mode="SIM", clock=lambda: now)) as p:
        assert not p.snapshot()["routes"] and not p.snapshot()["queue"]
        assert [r["revision"] for r in reports] == [1, 1, 1, 2]
        assert [r["segments"][1]["yaw"] for r in reports] == [1.2, 1.2, 1.2, -.6]
        assert all(a["run"]["ended_at"] <= b["run"]["started_at"] for a, b in zip(reports, reports[1:]))
        assert [p.report(r["id"]) for r in reversed(p.snapshot()["runs"])] == reports
