# SPDX-License-Identifier: Apache-2.0
"""Stopped W1 operator can abandon W2 without approving W2 or arming another job."""
from contextlib import closing
from dataclasses import replace
import math

import pytest

from hn_patrol.corridor import WAIT_S
from hn_patrol.energy import RESERVE
from hn_patrol.engine import Observation
from hn_patrol.route import CampusMap
from hn_patrol.sim_mission import drawn_patrol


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
