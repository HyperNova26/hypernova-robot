# SPDX-License-Identifier: Apache-2.0
"""M27 operator acceptance through the in-process MOCK boundary and real queue store."""
from contextlib import closing
from itertools import count
from types import SimpleNamespace

import pytest

from hn_gateway.gateway import Gateway
from hn_patrol import sim
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap


ZERO = (0., 0., 0.)


class Operator:
    """One browser session with a virtual monotonic clock independent of patrol time."""

    def __init__(self, patrol):
        self.now = 100.
        self.ids = count(1)
        self.app = Gateway(patrol, sim.Simulator(patrol), clock=lambda: self.now)
        self.token = self.claim("first")

    def claim(self, name):
        return self.app.handle("claim", body={"operator": name})["token"]

    def state(self):
        return self.app.handle("state", self.token)

    def command(self, action, *, op="command", **params):
        state = self.state()
        if action in ("arm", "pause", "resume", "cancel", "return"):
            params["run_id"] = state["run_id"]
        if "run_id" in params or action == "enqueue":
            params["expected_queue_version"] = state["queue_version"]
        request = dict(request_id=f"operator-{next(self.ids)}", ticket=state["session"]["ticket"],
                       action=action, params=params)
        return self.app.handle(op, self.token, request)

    def key(self, key=None, velocity=ZERO, *, ticket=None):
        vx, vy, wz = velocity
        packet = dict(seq=next(self.ids), ticket=ticket or self.state()["session"]["ticket"],
                      pressed=bool(key), keys=key, vx=vx, vy=vy, wz=wz)
        self.app.handle("teleop", self.token, packet)
        return packet

    def advance(self, seconds=.1, *, renew=True):
        if renew:
            ticket = self.state()["session"]["ticket"]
            self.app.handle("heartbeat", self.token, dict(seq=next(self.ids), ticket=ticket))
        self.now += seconds
        self.app.tick(seconds)
        return self.state()

    def dispatch(self):
        route = self.command("save", name="W1", points=[dict(x=1., y=0., inspect=True)])
        self.command("approve", **route)
        self.command("enqueue", route_id=route["route_id"])
        self.command("arm")
        armed = self.state()
        assert armed["queue_state"] == "ARMED" and not armed["run_id"] and armed["robot"]["command"] == ZERO
        moving = self.advance(.6)
        assert moving["phase"] == "NAV" and moving["robot"]["x"] > .2
        assert moving["goal"]["name"] == "W1" and moving["robot"]["control"] == "AUTO"
        return moving["goal"]


@pytest.fixture
def tab(monkeypatch):
    with closing(Patrol(":memory:", CampusMap.synthetic())) as patrol:
        browser = Operator(patrol)
        # Both the server and the MOCK actuator enforce a 200 ms deadline.
        monkeypatch.setattr(sim, "time", SimpleNamespace(monotonic=lambda: browser.now))
        yield browser


def test_f01_connected_tab_cannot_arm_with_stale_observations(tab):
    tab.command("stale", op="inject")
    state = tab.advance()
    robot = state["robot"]
    assert state["session"]["mine"] and robot["connected"] and not robot["sensor_fresh"]
    assert robot["fault"] == "STALE" and not robot["safe"] and not robot["stopped"]
    with pytest.raises(ValueError, match="WAIT_FOR_SAFE_STOP"):
        tab.command("arm")
    tab.command("clear", op="inject")
    restored = tab.advance(.6)
    assert restored["robot"]["sensor_fresh"] and restored["robot"]["stopped"]
    assert restored["queue_state"] == "DISARMED" and not restored["runs"]
    assert restored["robot"]["command"] == robot["command"] == ZERO


@pytest.mark.parametrize("key,wz", [("Z", .6), ("X", -.6)])
def test_f02_rotation_is_not_forward_motion(tab, key, wz):
    before = tab.state()["robot"]
    tab.key()
    tab.key(key, (0., 0., wz))
    r = tab.advance()["robot"]
    assert r["yaw"] == pytest.approx(before["yaw"] + .1*wz)
    assert r["angular_speed"] == r["wz"] == wz and not r["stopped"]
    assert r["speed"] == r["vx"] == r["vy"] == 0.
    assert (r["x"], r["y"], r["soc"]) == (before["x"], before["y"], before["soc"])


@pytest.mark.parametrize("key,vx,vy", [("W", .45, 0.), ("S", -.35, 0.), ("A", 0., .30), ("D", 0., -.30)])
def test_f09_measured_motion_and_release(tab, key, vx, vy):
    tab.key()
    tab.key(key, (vx, vy, 0.))
    r = tab.advance()["robot"]
    assert r["control"] == "TELEOP" and r["command"] == (vx, vy, 0.)
    assert (r["x"], r["y"], r["yaw"]) == pytest.approx((.1*vx, .1*vy, 0.))
    tab.key()
    released = tab.advance()["robot"]
    assert released["command"] == ZERO and not released["stopped"]
    assert tab.advance(.5)["robot"]["stopped"]


def test_f09_fresh_session_does_not_extend_an_old_command_or_view(tab):
    tab.key()
    old = tab.key("W", (.45, 0., 0.))
    assert tab.advance()["robot"]["vx"] > 0
    expired = tab.advance(.11)
    assert expired["session"]["mine"] and not expired["session"]["manual"]
    assert expired["robot"]["command"] == ZERO
    tab.advance(.6)
    tab.key()
    with pytest.raises(ValueError, match="오래"):
        tab.key("W", (.45, 0., 0.), ticket=old["ticket"])
    tab.command("stale", op="inject")
    assert not tab.state()["robot"]["camera_fresh"]
    tab.key()
    with pytest.raises(ValueError, match="가상 화면"):
        tab.key("W", (.45, 0., 0.))
    assert tab.advance()["robot"]["command"] == ZERO


def test_f10_single_owner_and_manual_detour_require_a_valid_rejoin(tab):
    first = tab.dispatch()
    with pytest.raises(ValueError, match="다른 조종"):
        tab.claim("second")
    with pytest.raises(PermissionError):
        tab.app.handle("command", "other", dict(action="pause"))
    tab.key()
    with pytest.raises(ValueError, match="자동 실행"):
        tab.key("A", (0., .3, 0.))
    assert tab.advance()["goal"]["id"] == first["id"]
    tab.command("pause")
    assert tab.advance(.7)["robot"]["stopped"]
    # Walk 60 cm across the 50 cm corridor boundary and then 15 cm back.
    for key, vy, steps in (("A", .3, 20), ("D", -.3, 5)):
        tab.key()
        for _ in range(steps):
            tab.key(key, (0., vy, 0.))
            s = tab.advance()
            assert s["robot"]["control"] == "TELEOP" and s["goal"] is None
        tab.key()
        held = tab.advance(.7)
        assert held["queue_state"] == "HELD" and held["robot"]["stopped"]
        if key == "A":
            assert held["robot"]["y"] == pytest.approx(.6)
            with pytest.raises(ValueError, match="cannot rejoin"):
                tab.command("resume")
    assert held["robot"]["y"] == pytest.approx(.45)
    tab.command("resume")
    goal = tab.advance()["goal"]
    assert goal["run_id"] == first["run_id"] and goal["attempt"] == 2 and goal["id"] != first["id"]
    assert goal["path"][0] == [held["robot"]["x"], held["robot"]["y"]]
    assert not tab.app.patrol.arrive(first["id"], first["run_id"], first["attempt"])
    assert tab.state()["goal"] == goal


@pytest.mark.parametrize("action,reason", [("cancel", "CANCELED"), ("stop", "STOP"), ("return", "EARLY_RETURN")])
def test_f11_terminal_request_waits_for_stop_and_rejects_late_arrival(tab, action, reason):
    goal = tab.dispatch()
    tab.command(action)
    requested = tab.state()
    assert requested["phase"] == ("PREPARE" if action == "return" else "STOPPING")
    assert requested["run_id"] == goal["run_id"] and not requested["robot"]["stopped"]
    assert not tab.app.patrol.arrive(goal["id"], goal["run_id"], goal["attempt"])
    braking = tab.advance()
    assert braking["run_id"] == goal["run_id"] and braking["robot"]["command"] == ZERO
    assert not braking["robot"]["stopped"]
    for _ in range(60):
        state = tab.advance()
        if not state["run_id"]:
            break
    assert not state["run_id"] and state["robot"]["stopped"]
    report = tab.app.handle("report", body=goal["run_id"])
    assert report["run"]["status"] == "CANCELED" and report["run"]["reason"] == reason
    assert not report["visits"] and "W1" in report["missed"]
    finished, = [e for e in report["events"] if e["kind"] == "FINISHED"]
    assert finished["detail"]["measured_stop"] and finished["at"] >= requested["now"]+.5
    if action == "return":
        assert finished["detail"]["xy"] == pytest.approx(state["station"])
        assert any(e["kind"] == "GOAL" and e["detail"]["goal"]["kind"] == "RETURN" for e in report["events"])


def test_f17_reconnect_restores_events_and_receipts_without_restoring_motion(tab):
    route = tab.command("save", name="W1", points=[dict(x=1., y=0.)])
    tab.command("approve", **route)
    start = tab.state()
    request = dict(request_id="enqueue-once", action="enqueue", ticket=start["session"]["ticket"],
                   params=dict(route_id=route["route_id"], expected_queue_version=start["queue_version"]))
    receipt = tab.app.handle("command", tab.token, request)
    tab.command("arm")
    moving = tab.advance(.6)
    cursor = moving["events"][-1]["id"]
    expired = tab.advance(1.5, renew=False)
    assert expired["reason"] == "DISCONNECTED" and expired["robot"]["command"] == ZERO
    assert expired["queue_state"] == "HELD" and not expired["session"]["mine"]
    tab.token = tab.claim("second")
    assert tab.app.handle("command", tab.token, request) == receipt
    events = tab.app.handle("events", body=cursor)
    assert [e["kind"] for e in events] == ["REVOKE", "HELD"]
    assert all(e["run_id"] == moving["run_id"] and e["detail"]["reason"] == "DISCONNECTED" for e in events)
    assert not tab.app.handle("events", body=events[-1]["id"])
    state = tab.advance(.6)
    assert state["run_id"] == moving["run_id"] and state["goal"] is None
    assert [q["id"] for q in state["queue"]] == [receipt["item_id"]]
    tab.key()
    old = tab.key("W", (.45, 0., 0.))
    assert tab.advance()["robot"]["vx"] > 0
    previous = tab.token
    assert tab.advance(1.5, renew=False)["robot"]["command"] == ZERO
    tab.token = tab.claim("third")
    with pytest.raises(PermissionError):
        tab.app.handle("teleop", previous, old)
    with pytest.raises(ValueError, match="버튼을 놓고"):
        tab.app.handle("teleop", tab.token, old)
    tab.key()
    with pytest.raises(ValueError, match="오래"):
        tab.key("W", (.45, 0., 0.), ticket=old["ticket"])
    assert tab.advance()["robot"]["command"] == ZERO


def test_f20_mock_record_and_control_stay_in_their_own_environment(tmp_path):
    db, campus = tmp_path/"state.sqlite", CampusMap.synthetic()
    with closing(Patrol(db, campus)) as patrol:
        tab = Operator(patrol)
        goal = tab.dispatch()
        assert tab.state()["mode"] == "MOCK"
        with pytest.raises(ValueError, match="지원하지 않는"):
            tab.command("stop", mode="REAL")
        with pytest.raises(ValueError, match="지원하지 않는"):
            tab.app.handle("replay", tab.token, dict(run_id=goal["run_id"]))
        assert tab.state()["goal"] == goal
        tab.command("stop")
        tab.advance(.7)
    with pytest.raises(ValueError, match="WRONG_ENVIRONMENT"):
        Patrol(db, campus, mode="SIM")
    for denied in ("REAL", "BENCH"):
        with pytest.raises(ValueError, match="SIMULATION_ONLY"):
            Patrol(db, campus, mode=denied)
    with closing(Patrol(db, campus)) as patrol:
        report = patrol.report(goal["run_id"])
        assert report["run"]["provenance"]["mode"] == "MOCK"
        assert report["run"]["reason"] == "STOP" and patrol.snapshot()["queue_state"] == "HELD"
