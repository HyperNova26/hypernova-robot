# SPDX-License-Identifier: Apache-2.0
"""M25 local sensor and SQLite tests. No ROS, camera or network is required."""
import base64
from copy import deepcopy
from dataclasses import replace
import hashlib

import pytest

from hn_patrol.engine import Observation, Patrol
from hn_patrol.inspection import classify_panel, panel_frame, verify_inspection
from hn_patrol.route import CampusMap


def arrive(p, goal):
    assert p.arrive(goal["id"], goal["run_id"], goal["attempt"])
    p.tick(Observation(goal["x"], goal["y"]))
    assert p.state["phase"] == "INSPECT"
    return dict(run_id=goal["run_id"], goal_id=goal["id"], attempt=goal["attempt"],
                waypoint=goal["name"], captured_at=p.clock())


@pytest.fixture
def checkpoint(tmp_path):
    now = [1800000000.]
    p = Patrol(tmp_path / "queue.db", CampusMap.synthetic(), mode="SIM", clock=lambda: now[0])
    try:
        p.enable_sensor_inspection()
        route = p.command("save", "save", name="inspection", points=p.map.demo_points()[0])
        p.command("approve", "approve", **route)
        p.command("enqueue", "enqueue", route_id=route["route_id"])
        p.command("arm", "arm")
        key = arrive(p, p.tick(Observation(0., 0.)))
        yield p, key, now
    finally:
        p.close()


@pytest.mark.parametrize("level,result", [(0, "NORMAL"), (80, "NORMAL"), (81, "UNKNOWN"),
                                          (174, "UNKNOWN"), (175, "INCIDENT"), (255, "INCIDENT")])
def test_panel_thresholds_and_lost_reference(level, result):
    frame = panel_frame(level)
    reading = classify_panel(frame)
    assert reading["result"] == result and reading["intensity"] == level
    assert base64.b64decode(reading["pixels_b64"]) == frame
    assert reading["sha256"] == hashlib.sha256(frame).hexdigest()
    assert classify_panel(bytes([level]) * 256)["result"] == "UNKNOWN"


@pytest.mark.parametrize("frame", [True, "NORMAL", bytearray(256), b"", b"x" * 255, b"x" * 257])
def test_invalid_pixels_never_complete_a_visit(checkpoint, frame):
    p, key, _ = checkpoint
    with pytest.raises(ValueError, match="PANEL_FRAME"):
        p.inspect_frame(frame, **key)
    assert not p.report(key["run_id"])["visits"]


def test_sensor_only_opt_in():
    for mode in ("MOCK", "SIM"):
        p = Patrol(":memory:", CampusMap.synthetic(), mode=mode)
        try:
            if mode == "MOCK":
                with pytest.raises(ValueError, match="SIM_ONLY"):
                    p.enable_sensor_inspection()
            assert not p.inspect_frame(panel_frame(10), run_id="old", goal_id="a", attempt=1, waypoint="W1")
        finally:
            p.close()


@pytest.mark.parametrize("wrong", [dict(run_id="old"), dict(goal_id="previous"), dict(attempt=True),
                                   dict(attempt=2), dict(waypoint="W2"), dict(target_id="other"),
                                   dict(captured_at=None), dict(captured_at=1800000000.1)])
def test_identity_freshness_and_label_bypass(checkpoint, wrong):
    p, key, now = checkpoint
    assert not p.inspect_frame(panel_frame(40), **dict(key, **wrong))
    assert not p.inspect("NORMAL", "fabricated", **{k: v for k, v in key.items() if k != "waypoint"})
    now[0] += .01
    p.tick(p.obs)
    assert not p.inspect_frame(panel_frame(40), **key)  # An older frame cannot borrow a newer pose.
    p.tick(replace(p.obs, stopped=False))
    assert not p.inspect_frame(panel_frame(40), **dict(key, captured_at=p.clock()))
    assert not p.report(key["run_id"])["visits"]


@pytest.mark.parametrize("frame,reason", [(None, "MISSING"), (panel_frame(125), "AMBIGUOUS"),
                                           (bytes(256), "AMBIGUOUS")])
def test_unconfirmed_evidence_is_preserved_across_retry(checkpoint, frame, reason):
    p, key, now = checkpoint
    assert p.inspect_frame(frame, **key)
    assert p.state["reason"] == "INSPECTION_UNKNOWN" and p.state["idx"] == 0
    run = key["run_id"]
    report = p.report(run)
    event, = [e for e in report["events"] if e["kind"] == "UNKNOWN"]
    record = verify_inspection(event, report["visits"][0])
    assert record["reason"] == reason and report["missed"][0] == "W1"
    assert (record["captured_at"] is None) == (frame is None)
    p.command("ack", "ack", event_id=event["id"], operator="Operator", note="Check target")
    assert not p.tick(p.obs) and p.state["queue_state"] == "HELD"
    p.command("retry", "resume")
    now[0] += .5
    fresh = arrive(p, p.tick(p.obs))
    assert not p.inspect_frame(panel_frame(40), **key)
    assert p.inspect_frame(panel_frame(40), **fresh)
    report = p.report(run)
    assert [(v["attempt"], v["result"]) for v in report["visits"]] == [(1, "UNKNOWN"), (2, "NORMAL")]
    assert "W1" not in report["missed"]


@pytest.mark.parametrize("callback_first", [True, False])
def test_timeout_is_an_explicit_missing_capture(checkpoint, callback_first):
    p, key, now = checkpoint
    now[0] += 10
    if callback_first:
        assert not p.inspect_frame(panel_frame(40), **key)
    p.tick(p.obs)
    assert not p.inspect_frame(panel_frame(40), **key)
    report = p.report(key["run_id"])
    visit, = report["visits"]
    event, = [e for e in report["events"] if e["kind"] == "UNKNOWN"]
    assert event["detail"]["reason"] == "INSPECTION_TIMEOUT"
    assert verify_inspection(event, visit)["reason"] == "MISSING"
    assert visit["result"] == "UNKNOWN" and p.state["queue_state"] == "HELD"


def test_alert_replay_and_operator_ack_survive_restart(checkpoint, tmp_path):
    p, key, now = checkpoint
    run = key["run_id"]
    cursor = p.events()[-1]["id"]
    assert p.inspect_frame(panel_frame(220), **key)
    assert not p.inspect_frame(panel_frame(220), **key)
    incident, = p.events(cursor)
    assert incident["kind"] == "INCIDENT" and incident["detail"]["severity"] == "WARNING"
    assert incident["run_id"] == run and not incident["ack_by"]
    now[0] += .2
    next_key = arrive(p, p.tick(p.obs))
    assert p.inspect_frame(panel_frame(40), **next_key)
    p.close()
    replay = Patrol(tmp_path / "queue.db", p.map, mode="SIM", clock=p.clock)
    try:
        assert replay.events(cursor)[0] == incident
        assert replay.state["sensor_inspection"] and replay.state["queue_state"] == "HELD"
        answer = dict(operator="Operator", note="Simulated lamp on", event_id=incident["id"])
        replay.command("ack", "ack", **answer)
        replay.command("ack", "ack", **answer)
        with pytest.raises(ValueError, match="ACK_UNKNOWN_OR_REPEAT"):
            replay.command("overwrite", "ack", **answer)
    finally:
        replay.close()
    restored = Patrol(tmp_path / "queue.db", p.map, mode="SIM", clock=p.clock)
    try:
        report = restored.report(run)
        assert report["run"]["provenance"]["inspection"] == "SIM_PANEL"
        alerts = [e for e in report["events"] if e["kind"] in ("INCIDENT", "NORMAL")]
        incident, normal = alerts
        assert (incident["ack_by"], incident["note"], incident["ack_at"]) == (
            answer["operator"], answer["note"], now[0])
        assert not normal["ack_by"]
        for e, v in zip(alerts, report["visits"], strict=True):
            assert verify_inspection(e, v)["pose"][:2] == e["detail"]["xy"]
        with pytest.raises(ValueError, match="INSPECTION_EVIDENCE"):
            verify_inspection(incident, report["visits"][1])
        for field, value in (("sha256", "bad"), ("pose", [0, 0, 0]), ("goal_id", "foreign"),
                             ("pixels_b64", "***"), ("result", "NORMAL"), ("captured_at", now[0]+1)):
            bad = deepcopy(incident)
            bad["detail"]["inspection"][field] = value
            with pytest.raises(ValueError, match="INSPECTION_EVIDENCE"):
                verify_inspection(bad, report["visits"][0])
    finally:
        restored.close()


def test_failed_alert_write_cannot_leave_a_visit_or_advance_the_queue(checkpoint):
    p, key, _ = checkpoint
    p.db.execute("""CREATE TEMP TRIGGER fail_alert BEFORE INSERT ON events WHEN NEW.kind='INCIDENT'
                    BEGIN SELECT RAISE(ABORT,'simulated event write failure'); END""")
    with pytest.raises(ValueError, match="STORAGE"):
        p.inspect_frame(panel_frame(220), **key)
    assert p.storage_fault and p.state["queue_state"] == "HELD" and p.state["idx"] == 0
    report = p.report(key["run_id"])
    assert not report["visits"] and not any(e["kind"] == "INCIDENT" for e in report["events"])


def test_identical_pixels_cannot_be_substituted_across_queued_runs(checkpoint):
    p, first, _ = checkpoint
    frame = panel_frame(40)
    p.command("second", "enqueue", route_id=1)
    assert p.inspect_frame(frame, **first)
    assert p.inspect_frame(frame, **arrive(p, p.tick(p.obs)))
    home = p.tick(p.obs)
    assert p.arrive(home["id"], home["run_id"], home["attempt"])
    p.tick(Observation(*p.map.station))
    second = arrive(p, p.tick(p.obs))
    assert second["run_id"] != first["run_id"]
    assert not p.inspect_frame(frame, **first)
    assert p.inspect_frame(frame, **second)
    visits = [p.report(k["run_id"])["visits"][0] for k in (first, second)]
    assert visits[0]["evidence"] != visits[1]["evidence"]
