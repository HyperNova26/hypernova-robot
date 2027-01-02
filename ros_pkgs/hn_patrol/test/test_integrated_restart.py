# SPDX-License-Identifier: Apache-2.0
"""M26 queue endurance with virtual time, real SQLite WAL and a lost process."""
from contextlib import closing
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from hn_patrol.engine import Observation, Patrol
from hn_patrol.inspection import panel_frame
from hn_patrol.route import CampusMap


START = 1_800_000_000.
DAY = 86_400
PERIOD = 900
JOBS = DAY // PERIOD
ABRUPT_EXIT = 73


def run_until_crash(path, active):
    # Advance through the idle gaps. These are simulated arrivals, not a
    # 24-hour claim about DDS, the gait or battery life.
    now = START
    p = Patrol(path, CampusMap.synthetic(), mode="SIM", clock=lambda: now)
    p.enable_sensor_inspection()
    saved = p.command("save", "save", name="W1", points=[dict(x=1., y=0., inspect=True)])
    p.command("approve", "approve", **saved)
    route = saved["route_id"]
    p.command("arm", "arm")
    for i in range(JOBS):
        now = START + PERIOD*i
        p.command(f"job-{i}", "enqueue", route_id=route, scheduled_at=now+1)
        assert p.tick(Observation(0., 0.)) is None
        now += 1
        for name, x in (("W1", 0.), ("HOME", 1.)):
            g = p.tick(Observation(x, 0.))
            assert g["name"] == name and g["attempt"] == 1
            now += 3
            assert p.arrive(g["id"], g["run_id"], 1)
            assert p.tick(Observation(g["x"], g["y"])) is None
            if name == "W1":
                assert p.inspect_frame(panel_frame(40), run_id=g["run_id"], attempt=1,
                                       goal_id=g["id"], waypoint=name, captured_at=now)
        assert p.state["phase"] == "IDLE"

    now = START + DAY
    if active:
        p.command("current", "enqueue", route_id=route)
    pending = p.command("pending", "enqueue", route_id=route, scheduled_at=now+30)
    p.command("repeat", "schedule", route_id=route, weekdays=list(range(7)), scheduled_at=now+60)
    old = p.tick(Observation(0., 0.))
    assert bool(old) == active
    print(json.dumps(dict(goal=old, pending=pending, version=p.state["queue_version"])), flush=True)
    # Simulate process loss with both committed and unfinished writes. Skip
    # normal teardown so recovery must read WAL and recover the writer lock.
    with p.transaction():
        p.write("DELETE FROM queue_items WHERE id=?", pending["item_id"])
        os._exit(ABRUPT_EXIT)


@pytest.mark.parametrize("active", [False, True], ids=["pending", "in-flight"])
def test_restart_after_virtual_day(tmp_path, active):
    path = tmp_path / "patrol.db"
    env = dict(os.environ, PYTHONPATH=str(Path(__file__).resolve().parents[1]) + os.pathsep +
               os.environ.get("PYTHONPATH", ""))
    child = subprocess.run([sys.executable, "-B", str(Path(__file__).resolve()), str(path), str(int(active))],
                           capture_output=True, text=True, env=env, timeout=30)
    assert child.returncode == ABRUPT_EXIT, child.stderr
    before = json.loads(child.stdout)
    old, pending = before["goal"], before["pending"]
    now = START + 3*DAY
    # A second relaunch at the same time must not create duplicate backfill.
    for attempt in range(2):
        with closing(Patrol(path, CampusMap.synthetic(), mode="SIM", clock=lambda: now)) as p:
            assert p.one("PRAGMA integrity_check")["integrity_check"] == "ok"
            assert not p.rows("PRAGMA foreign_key_check")
            assert p.one("SELECT COUNT(*) AS n FROM runs WHERE status='SUCCEEDED'")["n"] == JOBS
            assert p.one("SELECT COUNT(*) AS n FROM visits")["n"] == 2*JOBS
            missed = p.rows("SELECT scheduled_at FROM queue_items WHERE reason='MISSED' AND status='CANCELED' "
                            "ORDER BY scheduled_at")
            assert [q["scheduled_at"] for q in missed] == [START + n*DAY + 60 for n in (1, 2)]
            assert p.state["sensor_inspection"] and p.state["reason"] == "RESTART"
            assert p.state["queue_state"] == "HELD" and p.state["goal"] is None
            assert [q["id"] for q in p.pending(now)] == [pending["item_id"]]
            # Replayed successful responses are not renewed motion permission.
            assert p.command("pending", "enqueue", route_id=1, scheduled_at=START+DAY+30) == pending
            p.command("arm", "arm")
            if old:
                assert not p.arrive(old["id"], old["run_id"], old["attempt"])
            for connected in (False, True, True):
                assert p.tick(Observation(0., 0., connected=connected)) is None
            assert p.state["queue_state"] == "HELD" and p.state["goal"] is None
            action = "resume" if active else "arm"
            with pytest.raises(ValueError, match="QUEUE_VERSION"):
                p.command("stale", action, expected_queue_version=before["version"])
            if attempt == 1:
                p.command("fresh", action, expected_queue_version=p.state["queue_version"])
                current = p.tick(Observation(0., 0.))
                if old:
                    assert current["run_id"] == old["run_id"] and current["attempt"] == 2
                    assert current["id"] != old["id"] and not p.arrive(old["id"], old["run_id"], 1)
                else:
                    assert p.state["item"] == pending["item_id"] and current["attempt"] == 1


if __name__ == "__main__":
    run_until_crash(Path(sys.argv[1]), bool(int(sys.argv[2])))
