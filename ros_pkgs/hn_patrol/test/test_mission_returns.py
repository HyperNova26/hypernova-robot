# SPDX-License-Identifier: Apache-2.0
"""Route review, operator return requests and restart at the virtual station."""
from contextlib import closing
from dataclasses import replace
from functools import partial
import math

import pytest

from hn_patrol.corridor import WAIT_S
from hn_patrol.energy import RESERVE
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


W1 = Observation(1., 0., control="NONE")


@pytest.fixture
def patrol(tmp_path):
    with closing(drawn_patrol(tmp_path/"queue.db", CampusMap.synthetic(), clock=lambda: 100.)) as p:
        route = p.command("save", "save", name="도서관 왕복", points=[[1., 0.], [3., 0.]])
        p.command("approve", "approve", **route)
        for request in ("current", "next"):
            p.command(request, "enqueue", route_id=route["route_id"])
        p.command("arm", "arm")
        goal = p.tick(Observation(0., 0.))
        assert p.arrive(goal["id"], goal["run_id"], goal["attempt"])
        assert not p.tick(W1)
        assert p.tick(W1)["name"] == "W2"
        yield p


def manual(p, stopped=W1):
    p.command("pause", "pause")
    p.require_rejoin()
    assert not p.tick(replace(W1, stopped=False, control="TELEOP", speed=.2))
    assert not p.snapshot()["return_review"]
    assert not p.tick(stopped)
    return p.snapshot()["return_review"]


@pytest.mark.parametrize("case", ["low_after_manual", "blocked_forward", "operator_choice"])
def test_review_only_consumes_approved_return_and_holds_next_job(patrol, case):
    p = patrol
    old = p.state["goal"]
    pose = replace(W1, soc=RESERVE+p.energy.cost(1.)) if case == "low_after_manual" else W1
    if case == "blocked_forward":
        p.set_exclusions([[2.5, 0., .45]])
        assert not p.tick(pose) and not p.snapshot()["return_review"]
        with pytest.raises(ValueError, match="WAIT_FOR_CLEARANCE"):
            p.command("too-soon", "return")
        p.clock = lambda: 100. + WAIT_S
        assert not p.tick(pose)
    else:
        manual(p, pose)
    s = p.snapshot()
    home = s["return_review"]
    assert s["review_required"] and s["phase"] == "HELD"
    assert bool(s["detour"]) == (case == "operator_choice")
    assert home["path"] == [pose.xy, p.map.station] and home["remaining_m"] == 1.
    assert home["required_soc"] == pytest.approx(.102)
    assert not p.tick(pose) and not p.state["early"]
    wrong = s["detour"]["token"] if s["detour"] else "not-approved"
    for action, args in [("return", {}), ("return", {"return_token": wrong}),
                         ("resume", {"return_token": home["token"]}),
                         ("resume", {"detour_token": home["token"]})]:
        with pytest.raises(ValueError):
            p.command("wrong", action, **args)
        assert p.state["phase"] == "HELD" and p.state["attempt"] == old["attempt"]
    p.command("approved", "return", return_token=home["token"], run_id=old["run_id"],
              expected_queue_version=s["queue_version"])
    assert not p.state["goal"] and not p.snapshot()["review_required"]
    assert not p.snapshot()["return_review"] and not p.snapshot()["detour"]
    with pytest.raises(ValueError, match="DETOUR_CHANGED"):
        p.command("replay", "return", return_token=home["token"])
    assert not p.arrive(old["id"], old["run_id"], old["attempt"])
    goal = p.tick(pose)
    assert goal["kind"] == "RETURN" and goal["path"] == home["path"]
    assert goal["attempt"] == old["attempt"] + 1 and goal["run_id"] == old["run_id"]
    assert p.arrive(goal["id"], goal["run_id"], goal["attempt"])
    for _ in range(2):
        assert not p.tick(Observation(0., 0., soc=pose.soc-p.energy.cost(1.)))
    report = p.report(old["run_id"])
    assert report["run"]["status"] == "CANCELED" and report["run"]["reason"] == "EARLY_RETURN"
    assert [v["name"] for v in report["visits"]] == ["W1"]
    assert p.state["queue_state"] == "HELD" and [q["status"] for q in p.snapshot()["queue"]] == ["PENDING"]
    assert [e["detail"]["proposal"] for e in report["events"] if e["kind"] == "RETURN_REVIEWED"] == [home]


@pytest.mark.parametrize("change", ["regrant", "pose", "lost", "closure", "stale", "tamper", "route"])
def test_return_token_cannot_outlive_review(patrol, change):
    p = patrol
    review = manual(p)
    if change == "regrant":
        p.require_rejoin()
        p.tick(W1)
    elif change == "pose":
        p.tick(replace(W1, x=1.12))
    elif change == "lost":
        p.tick(replace(W1, nav_fault="LOCALIZATION_LOST"))
        p.tick(W1)
        assert not p.snapshot()["return_review"]
    elif change == "closure":
        p.set_exclusions([[0., 0., .1]])
        p.tick(W1)
        assert not p.snapshot()["return_review"]
        p.set_exclusions([])
        p.tick(W1)
    elif change == "stale":
        p.clock = lambda: 101.
    elif change == "tamper":
        p.state["return_review"]["path"][0][1] = .1
    else:
        p.write("UPDATE routes SET approved=0")
    with pytest.raises(ValueError):
        p.command("late", "return", return_token=review["token"])
    assert not p.state["goal"] and not p.state["early"] and p.state["phase"] == "HELD"


@pytest.mark.parametrize("action, key, arg", [("resume", "detour", "detour_token"),
                                              ("return", "return_review", "return_token")])
def test_review_from_previous_stop_cannot_replace_current_proposal(patrol, action, key, arg):
    """Even an intact proposal at the same pose belongs to just one manual grant."""
    p = patrol
    manual(p)
    old = p.snapshot()[key]
    p.require_rejoin()
    assert not p.tick(W1)
    current = p.snapshot()[key]
    assert current["sequence"] > old["sequence"] and current["path"] == old["path"]
    p.state[key] = old
    with pytest.raises(ValueError, match="DETOUR_CHANGED"):
        p.command("late", action, **{arg: old["token"]})
    assert p.state["phase"] == "HELD" and not p.state["goal"]
    assert not p.state["early"] and not p.state.get("station_review")


@pytest.mark.parametrize("stage", ["approval", "dispatch"])
@pytest.mark.parametrize("change", [dict(soc=.101), dict(yaw=math.pi/2), dict(station_available=False),
                                   dict(pack="other"), dict(charging=True), dict(docked=True),
                                   dict(connected=False), dict(obstacle=True), dict(stopped=False),
                                   dict(command=(.2, 0., 0.))])
def test_changed_observation_cannot_authorize_motion(patrol, stage, change):
    p = patrol
    review = manual(p)
    if stage == "approval":
        assert not p.tick(replace(W1, **change))
        with pytest.raises(ValueError):
            p.command("late", "return", return_token=review["token"])
    else:
        p.command("approve-return", "return", return_token=review["token"])
        assert not p.tick(replace(W1, **change))
        assert not p.tick(W1) and p.state["phase"] == "HELD"
    assert not p.state["goal"]


def test_closure_after_approval_requires_a_new_review_even_if_reopened(patrol):
    p = patrol
    review = manual(p)
    p.command("approve-return", "return", return_token=review["token"])
    p.set_exclusions([[0., 0., .1]], sensed=True)
    p.set_exclusions([], sensed=True)
    assert not p.tick(W1) and p.state["phase"] == "HELD"
    assert p.snapshot()["detour"]["goal_kind"] == "RETURN"
    assert not p.snapshot()["return_review"]


def test_before_review_both_the_return_corridor_and_its_own_reserve_must_be_available(patrol):
    p = patrol
    assert not manual(p, replace(W1, soc=.101))
    p.set_exclusions([[0., 0., .1]])
    assert not p.tick(W1) and not p.snapshot()["return_review"]
    with pytest.raises(ValueError, match="RETURN_APPROVAL_REQUIRED"):
        p.command("blind", "return")
    assert not p.tick(replace(W1, x=1., y=.7)) and not p.snapshot()["return_review"]
    p.set_exclusions([])
    assert not p.tick(replace(W1, x=1., y=.7)) and not p.snapshot()["return_review"]
    assert not p.tick(W1) and p.snapshot()["return_review"]
