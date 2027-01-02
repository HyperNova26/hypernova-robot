# SPDX-License-Identifier: Apache-2.0
"""Reopen a SIM queue and compare the reviewed leg with the next dispatched goal."""
from contextlib import closing
from dataclasses import replace
from functools import partial
import math

import pytest

from hn_patrol.engine import Observation
from hn_patrol.recovery import RecoveryPatrol
from hn_patrol.route import CampusMap
from hn_patrol.sim_mission import drawn_patrol


@pytest.fixture
def reopen(tmp_path):
    return partial(drawn_patrol, tmp_path/"queue.db", CampusMap.synthetic(), clock=lambda: 1_800_000_000.)


def launch(p, points, soc=.9):
    saved = p.command("save", "save", name="test", points=points)
    p.command("approve", "approve", **saved)
    p.command("enqueue", "enqueue", route_id=saved["route_id"])
    p.command("arm", "arm")
    return p.tick(Observation(0., 0., soc=soc))


def interrupt(reopen, kind):
    # The unfinished patrol is north of the corner. The station is west.
    pose = Observation(1., 0., yaw=math.pi/2 if kind == "PATROL" else 0.)
    with closing(reopen()) as p:
        first = launch(p, [dict(x=1., y=2., original=[[1., 0.]])])
        if kind == "CHARGE":
            pose = replace(pose, soc=.103)
            assert p.tick(pose) is None and p.state["phase"] == "BRAKE"
        elif kind == "RETURN":
            p.tick(pose)
            p.command("return", "return")
            pose = replace(pose, soc=.103)
        goal = p.tick(pose)
        assert goal["kind"] == kind and goal["run_id"] == first["run_id"]
        return pose, goal, p.state["charge_id"]


@pytest.mark.parametrize("recovery", [False, True])
@pytest.mark.parametrize("kind", ["PATROL", "RETURN", "CHARGE"])
def test_review_and_first_dispatch_have_the_same_target(tmp_path, reopen, recovery, kind):
    if recovery:
        reopen = partial(RecoveryPatrol, tmp_path/"queue.db", CampusMap.synthetic(), anchors={})
    pose, before, cid = interrupt(reopen, kind)
    with closing(reopen()) as p:
        assert p.tick(pose) is None and p.state["queue_state"] == "HELD"
        proposal = p.snapshot()["detour"]
        assert proposal["goal_kind"] == kind and proposal["name"] == before["name"]
        assert proposal["charge_id"] == cid == p.state["charge_id"]
        assert proposal["path"] == [pose.xy, [1., 2.] if kind == "PATROL" else [0., 0.]]
        if kind != "PATROL":
            assert proposal["remaining_m"] == 1.
        with pytest.raises(ValueError, match="DETOUR_APPROVAL_REQUIRED"):
            p.command("blind", "resume")
        p.command("resume", "resume", detour_token=proposal["token"])
        assert p.state["goal"] is None
        goal = p.tick(pose)
        assert goal["path"] == proposal["path"] and goal["name"] == proposal["name"]
        assert goal["kind"] == kind and goal["run_id"] == before["run_id"]
        assert goal["attempt"] == before["attempt"] + 1 and goal["id"] != before["id"]
        assert not p.arrive(before["id"], before["run_id"], before["attempt"])
        assert not p.state.get("station_review")


@pytest.mark.parametrize("kind", ["CHARGE", "RETURN"])
def test_recheck_reserve_alignment_and_reboot_before_dispatch(reopen, kind):
    pose, before, _ = interrupt(reopen, kind)
    with closing(reopen()) as p:
        assert not p.tick(replace(pose, soc=.101)) and not p.snapshot()["detour"]
        assert p.state["reason"] == "INTERVENTION"
        assert not p.tick(replace(pose, yaw=math.pi/2))
        with pytest.raises(ValueError, match="REJOIN_ALIGNMENT"):
            p.command("wrong", "resume", detour_token=p.snapshot()["detour"]["token"])
        assert not p.tick(pose)
        old = p.snapshot()["detour"]["token"]
        assert not p.tick(replace(pose, soc=.101))
        with pytest.raises(ValueError, match="INSUFFICIENT_RESERVE"):
            p.command("insufficient", "resume", detour_token=old)
        assert not p.tick(replace(pose, soc=.102))  # 1 m plus the full reserve
        p.command("resume", "resume", detour_token=old)
    with closing(reopen()) as p:
        assert not p.tick(pose) and p.state["phase"] == "HELD"
        review = p.snapshot()["detour"]
        assert review["token"] != old and review["attempt"] == before["attempt"] + 1
        with pytest.raises(ValueError, match="DETOUR_APPROVAL_REQUIRED"):
            p.command("replay", "resume", detour_token=old)
        p.command("again", "resume", detour_token=review["token"])
        assert not p.tick(replace(pose, soc=.101))
        assert p.state["phase"] == "HELD" and not p.state.get("station_review")


@pytest.mark.parametrize("changed", ["pose", "closure", "station"])
def test_station_approval_cannot_start_a_changed_approach(reopen, changed):
    pose, _, _ = interrupt(reopen, "CHARGE")
    with closing(reopen()) as p:
        p.set_exclusions([[1., 2., .1]])  # blocks W1, not the charger
        assert not p.tick(pose)
        p.command("resume", "resume", detour_token=p.snapshot()["detour"]["token"])
        if changed == "pose":
            pose = replace(pose, x=.8)
        elif changed == "closure":
            p.set_exclusions([[0., 0., .1]])
        else:
            pose = replace(pose, station_available=False)
        assert p.tick(pose) is None and p.state["phase"] == "HELD"
        assert not p.state.get("station_review")


@pytest.mark.parametrize("mid", [False, True])
def test_stationary_retry_does_not_authorize_motion(reopen, mid):
    if mid:
        interrupt(reopen, "CHARGE")
    else:
        with closing(reopen()) as p:
            assert not launch(p, [[2., 0.]], soc=.101)
    o = Observation(0., 0., soc=.101)
    with closing(reopen()) as p:
        assert not p.tick(o) and p.state["review_kind"] == "CHARGE_RETRY"
        assert not p.snapshot()["detour"]
        for i, unsafe in enumerate([dict(stopped=False), dict(docked=True), dict(charging=True),
                                    dict(pack="different"), dict(station_available=False)]):
            assert not p.tick(replace(o, **unsafe))
            with pytest.raises(ValueError):
                p.command(f"unsafe-{i}", "resume")
        assert not p.tick(o)
        p.command("retry", "resume")
        assert not p.tick(replace(o, x=.3)) and p.state["phase"] == "HELD"


def test_completed_mid_charge_restarts_on_the_approved_departure(reopen):
    with closing(reopen()) as p:
        w1 = launch(p, [[1., 0.], [2., 0.]])
        assert p.arrive(w1["id"], w1["run_id"], w1["attempt"])
        assert not p.tick(Observation(1., 0.))
        assert p.tick(Observation(1., 0.))["name"] == "W2"
        low = Observation(1.5, 0., soc=.104)
        assert not p.tick(low)
        goal = p.tick(low)
        assert goal["kind"] == "CHARGE"
        assert p.arrive(goal["id"], goal["run_id"], goal["attempt"])
        assert not p.tick(Observation(0., 0., soc=.101))
    with closing(reopen()) as p:
        dock = Observation(0., 0., soc=.101)
        assert not p.tick(dock) and p.state["review_kind"] == "CHARGE_RETRY"
        p.command("retry", "resume")
        assert not p.tick(dock) and p.state["phase"] == "DOCK"
        assert not p.tick(replace(dock, docked=True)) and p.state["phase"] == "CHARGING"
        assert not p.tick(replace(dock, docked=True, charging=True, soc=.9))
        assert not p.tick(Observation(0., 0.)) and p.state["reason"] == "RESUME_REQUIRED"
    with closing(reopen()) as p:
        assert not p.tick(Observation(0., 0.))
        review = p.snapshot()["detour"]
        assert review["goal_kind"] == "PATROL" and review["name"] == "W2"
        assert review["path"] == [[0., 0.], [1., 0.], [2., 0.]]
        p.command("depart", "resume", detour_token=review["token"])
        resumed = p.tick(Observation(0., 0.))
        assert resumed["name"] == "W2" and resumed["path"] == review["path"]
