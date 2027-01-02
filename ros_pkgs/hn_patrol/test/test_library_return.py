# SPDX-License-Identifier: Apache-2.0
"""PAIR360 v3 mission logic with a deterministic pose and battery source."""
from contextlib import closing
import math

import pytest

from hn_patrol.corridor import clear
from hn_patrol.energy import RESERVE
from hn_patrol.engine import Observation, length
from hn_patrol.route import CampusMap
from hn_patrol.sim_mission import drawn_patrol
from sim_scenarios.pilot_corridor import offline_grid
from sim_scenarios.patrol_routes import campus_routes


@pytest.mark.parametrize("case", ["manual", "forward_closed", "continue", "auto", "pause"])
def test_library_w1_return_or_continue(nav2_v3, case):
    terrain = nav2_v3.parent/"pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml"
    if not terrain.exists():
        pytest.skip("optional v3 terrain exclusion layer is not installed")
    campus = CampusMap.load(nav2_v3, sim_nogo_yaml=terrain)
    now = 100.
    x, y = campus.station
    w1 = [x+6., y]
    initial = .6697 if case in ("continue", "forward_closed") else .645
    with closing(drawn_patrol(":memory:", campus, nav2_costmap=offline_grid(campus), clock=lambda: now)) as p:
        def tick(xy, soc, control="AUTO", moving=False):
            nonlocal now
            now += .05
            return p.tick(Observation(*xy, soc=soc, speed=.4 if moving else 0., stopped=not moving, control=control))

        saved = p.command("save", "save", **campus_routes(campus)[1])
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        first = tick(campus.station, initial)
        run = first["run_id"]
        assert first["name"] == "W1" and length(first["path"]) == pytest.approx(6.)
        for i in range(1, 301):
            tick([x+.02*i, y], initial-p.energy.cost(.02*i), moving=True)
        assert p.arrive(first["id"], run, first["attempt"])
        for _ in range(12):
            tick(w1, initial-p.energy.cost(6.))
        assert p.inspect("NORMAL", "sim://W1/fixture", run_id=run, attempt=first["attempt"],
                         goal_id=first["id"], captured_at=now)
        current = initial-p.energy.cost(6., 1)
        next_leg = tick(w1, current)
        assert next_leg["name"] == "W2"
        required = p.state["required_soc"]
        if case == "forward_closed":
            b = next(b for b in next_leg["path"] if math.dist(w1, b) > 1.5)
            center = [u + (v-u)*1.5/math.dist(w1, b) for u, v in zip(w1, b)]
            p.set_exclusions([[*center, .45]])
            assert p.state["phase"] == "WAIT_CLEAR"
            for _ in range(64):
                tick(w1, current, "NONE")
        elif case != "auto":
            p.command("pause", "pause")
        if case in ("manual", "continue"):
            p.require_rejoin()
            # Back up 1.5 m on the approved prefix and return to W1.
            for i in range(1, 151):
                xy = [w1[0]-.02*min(i, 150-i), y]
                assert campus._clear(xy, w1)
                tick(xy, current-p.energy.cost(.02*i), "TELEOP", True)
        soc = current if case == "forward_closed" else current-p.energy.cost(3.)
        for _ in range(12):
            tick(w1, soc, "AUTO" if case == "auto" else "NONE")
        assert (soc < required) == (case in ("manual", "auto", "pause"))
        if case == "auto":
            assert p.state["goal"]["kind"] == "CHARGE" and p.state["charge_id"]
            return
        state = p.snapshot()
        assert state["phase"] == "HELD" and not state["goal"]
        if case == "pause":
            p.command("return", "return")
        else:
            home = state["return_review"]
            assert home["required_soc"] == pytest.approx(RESERVE+p.energy.cost(6.))
            assert home["required_soc"] < soc
            assert clear(home["path"], state["exclusions"]) and home["remaining_m"] == pytest.approx(6.)
            with pytest.raises(ValueError, match="RETURN_APPROVAL_REQUIRED"):
                p.command("blind", "return")
            if case == "continue":
                p.command("continue", "resume", detour_token=state["detour"]["token"])
                assert tick(w1, soc)["name"] == "W2"
                return
            assert not state["detour"]
            with pytest.raises(ValueError, match="DETOUR_APPROVAL_REQUIRED"):
                p.command("resume", "resume")
            p.command("approved", "return", return_token=home["token"], run_id=run,
                      expected_queue_version=state["queue_version"])
        goal = tick(w1, soc)
        assert goal["kind"] == "RETURN" and goal["path"][-1] == campus.station
        for i in range(1, 301):
            tick([w1[0]-.02*i, y], soc-p.energy.cost(.02*i), moving=True)
        assert p.arrive(goal["id"], run, goal["attempt"])
        for _ in range(12):
            tick(campus.station, soc-p.energy.cost(6.))
        report = p.report(run)
        assert report["run"]["reason"] == "EARLY_RETURN" and p.state["queue_state"] == "HELD"
        assert [v["name"] for v in report["visits"]] == ["W1"] and "W2" in report["missed"]
        print(f"{case} SOC={soc:.4f} continue={required:.6f} return={RESERVE+p.energy.cost(6.):.4f} "
              f"at_station={p.obs.xy} status={report['run']['status']} missed={report['missed']}")
