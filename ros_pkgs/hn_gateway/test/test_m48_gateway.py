# SPDX-License-Identifier: Apache-2.0
"""Replace only the console while the same Patrol, SQLite store and robot keep running."""
from concurrent.futures import Future
from contextlib import closing

import pytest

from hn_gateway.gateway import Gateway
from hn_gateway.server import Server
from hn_gateway.sim_gateway import SimGateway
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator
from test_sim_teleop import Rig


@pytest.fixture
def robot():
    with closing(Patrol(":memory:", CampusMap.synthetic())) as patrol:
        sim = Simulator(patrol)
        sim.seed_demo()
        yield sim


def claim(app):
    return app.handle("claim", body={"operator": "operator"})["token"]


def ticket(app, token):
    return app.handle("state", token)["session"]["ticket"]


@pytest.mark.parametrize("existing", [False, True])
def test_first_claim_cannot_continue_an_unattended_run(robot, existing):
    p = robot.patrol
    old = Gateway(p, robot) if existing else None
    if old:
        original = claim(old)
    p.command("first-job", "enqueue", route_id=1)
    p.command("next-job", "enqueue", route_id=2)
    p.command("arm-queue", "arm")
    robot.step(.3)
    goal = p.state["goal"]
    assert goal and robot.speed > 0

    app = Gateway(p, robot)
    assert not robot.connected and not any(robot.command)
    assert p.state["queue_state"] == "HELD" and p.state["reason"] == "DISCONNECTED"
    assert p.state["goal"] is None and p.state["run_id"] == goal["run_id"]
    token = claim(app)  # Deliberately precedes the new gateway's first tick.
    if old:
        assert old.token is None and not old.tickets
        with pytest.raises(PermissionError):
            app.handle("release", original, {})
        with pytest.raises(ValueError, match="GATEWAY_REPLACED"):
            old.tick(.05)
    app.tick(.8)
    state = app.handle("state", token)
    assert not any(robot.command) and len(state["queue"]) == 2
    app.handle("command", token, dict(request_id="resume-job", action="resume",
               ticket=state["session"]["ticket"], params=dict(run_id=goal["run_id"],
               expected_queue_version=state["queue_version"])))
    app.tick(.05)
    assert p.state["goal"]["attempt"] == goal["attempt"] + 1
    assert p.state["run_id"] == goal["run_id"] and robot.speed > 0


def test_parked_requests_and_late_cleanup_cannot_control_replacement(robot):
    server = Server.__new__(Server)
    old = server.gateway = Gateway(robot.patrol, robot)
    original = claim(old)
    stamp = ticket(old, original)
    old.handle("teleop", original, dict(pressed=False, ticket=stamp, seq=1))
    press = dict(pressed=True, ticket=stamp, vx=.45, vy=0., wz=0.)
    old.handle("teleop", original, dict(press, seq=2))
    old.tick(.05)
    assert robot.speed > 0
    pending = [(2, 1, Future(), "teleop", original, dict(press, seq=3)),
               (2, 2, Future(), "claim", "", dict(operator="delayed"))]

    app = Gateway(robot.patrol, robot)
    assert robot.manual is None and not any(robot.command)
    for job in pending:
        server._dispatch(job)
        with pytest.raises(ValueError, match="GATEWAY_REPLACED"):
            job[2].result()
    token = claim(app)
    app.tick(.6)
    fresh = dict(press, ticket=ticket(app, token))
    with pytest.raises(ValueError, match="놓고"):
        app.handle("teleop", token, dict(fresh, seq=1))
    app.handle("teleop", token, dict(fresh, pressed=False, seq=2))
    app.handle("teleop", token, dict(fresh, seq=3))
    old._disconnect()  # SecureServer's finally block may run after replacement.
    app.tick(.05)
    assert robot.speed > 0 and robot.connected and app.token == token


def test_sim_rebind_checks_adapter_before_retiring_the_live_grant():
    with closing(Patrol(":memory:", CampusMap.synthetic(), mode="SIM", web_nav2=True)) as p:
        rig = Rig(p)
        generation = rig.moving()
        with pytest.raises(ValueError, match="WRONG_ENVIRONMENT"):
            SimGateway(p, rig.world, teleop=True)
        assert rig.app.token == rig.token and rig.world.manual.generation == generation
        rig.driver.revoke.assert_not_called()
        app = SimGateway(p, rig.world)
        rig.driver.revoke.assert_called_once()
        assert not rig.world.manual.generation and not app.token
        with pytest.raises(ValueError, match="GATEWAY_REPLACED"):
            rig.app._heartbeat_ticket(rig.token)


def test_sim_handoff_vetoes_inflight_manual_and_auto_even_after_separation():
    with closing(Patrol(":memory:", CampusMap.synthetic(), mode="SIM", web_nav2=True)) as p:
        rig = Rig(p)
        gen = rig.moving()
        manual = rig.world.manual
        now = int(rig.now * 1000)
        sample = (.45, 0., 0.)
        assert manual.permits(gen, now, sample)
        assert p.state["charge_id"] is None
        p.state["handoff"] = "pending"
        # The last actuator veto must work even before the next poll.
        assert not manual.permits(gen, now, sample)
        manual.poll(rig.now)
        rig.driver.revoke.assert_called_once()
        assert not manual.generation
        rig.motion.mode = rig.motion.AUTO
        assert not manual.permits_auto(gen, now)
        rig.motion.mode = 0
        with pytest.raises(ValueError, match="HANDOFF_PENDING"):
            rig.prepare()


@pytest.mark.parametrize("action", ["record_charge", "approve_idle", "approve_queue", "resume_attended"])
def test_local_attendant_actions_never_reach_patrol(robot, action, monkeypatch):
    app = Gateway(robot.patrol, robot)
    token = claim(app)
    request = dict(action=action, request_id="local-only", ticket=ticket(app, token))
    monkeypatch.setattr(robot.patrol, "command", lambda *_args, **_kw: pytest.fail("local command forwarded"))
    with pytest.raises(ValueError, match="지원하지 않는 명령"):
        app.handle("command", token, request)


@pytest.mark.parametrize("action", ["arm", "resume", "return", "confirm_position"])
def test_handoff_blocks_remote_motion_before_dispatch(robot, action):
    app = Gateway(robot.patrol, robot)
    token = claim(app)
    request = dict(action=action, request_id="motion-on-hold", ticket=ticket(app, token),
                   params=dict(run_id="current", expected_queue_version=robot.patrol.state["queue_version"]))
    robot.patrol.state["handoff"] = "pending"
    with pytest.raises(ValueError, match="HANDOFF_PENDING"):
        app.handle("command", token, request)


@pytest.mark.parametrize("boundary", ["release", "expiry", "replace"])
def test_cached_results_do_not_cross_grants_or_reapply_stimuli(robot, boundary):
    now = 10.
    app = Gateway(robot.patrol, robot, clock=lambda: now)
    token = claim(app)
    request = dict(action="save", request_id="save-route", ticket=ticket(app, token),
                   params=dict(name="review", points=[dict(x=1., y=0.)]))
    receipt = app.handle("command", token, request)
    assert receipt["token"] and app.handle("command", token, request) == receipt
    stimulus = dict(action="clear", request_id="clear-sim", ticket=ticket(app, token))
    app.handle("inject", token, stimulus)
    robot.inject("tilt")
    if boundary == "replace":
        app = Gateway(robot.patrol, robot)
    elif boundary == "expiry":
        now = app.lease
    else:
        app.handle("release", token, {})
    new = claim(app)
    for op, body in (("command", request), ("inject", stimulus)):
        for retry in (body, dict(body, ticket=ticket(app, new))):
            with pytest.raises(ValueError, match="REQUEST_SESSION_CHANGED"):
                app.handle(op, new, retry)
    assert robot.fault == "tilt"
