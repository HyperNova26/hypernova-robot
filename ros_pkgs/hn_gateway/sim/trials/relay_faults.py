# SPDX-License-Identifier: Apache-2.0
"""Interrupt the live WSS link, leaving the same 12-axis plant and database running."""
import asyncio
import time

import aiohttp

from hn_gateway.gateway import DEADMAN
from hn_patrol.route import CampusMap
from trials.sim_http_trial import stopped


async def restart(remote):
    remote.relay.kill()
    remote.relay.wait(timeout=3)
    await remote.ws.close()
    await remote.start_server()
    await remote.connect()


async def supervisor(remote):
    ws, _ = await remote.login("supervisor")
    state = await remote.rpc("state", "", None, (200,), ws)
    grant = state["session"]["grant"]
    assert grant
    return ws, grant


async def revoke(remote, ws, grant):
    try:
        result = await remote.rpc("revoke", "", {"grant": grant}, (200,), ws)
        assert result == {"revoked": True}
        async with asyncio.timeout(4):
            msg = await remote.ws.receive()
            assert msg.type in (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED)
        await remote.connect()
    finally:
        await ws.close()


def prepare(op):
    ready = op.wait(lambda x: stopped(x) and x["nav2"]["motion_stopped"] and
                    x["teleop"]["ready"] and x["robot"]["camera_fresh"], 20)
    generation = op.manual(ready, pressed=False, prepare=True, frame_step=ready["camera"]["step"])["generation"]
    op.heartbeat(op.state(False))
    state = op.wait(lambda x: x["teleop"]["fresh"], 5)
    assert state["teleop"]["generation"] == generation
    return state, dict(pressed=True, generation=generation, keys="KeyW", vx=.45, vy=0., wz=0.)


def manual(op, run, metrics):
    op.inspect_point(run, 1)
    op.wait(lambda x: x["detour"] and x["nav2"]["motion_stopped"], 35)
    remote = op.remote
    s, params = prepare(op)
    begin = time.monotonic()
    time.sleep(DEADMAN + .05)
    metrics["delay_s"] = time.monotonic()-begin
    denied = op.manual(s, expect=(400,), frame_step=s["camera"]["step"], **params)
    assert denied in ("TELEOP_EXPIRED", "TELEOP_GENERATION", "TELEOP_PENDING", "CAMERA_EXPIRED"), denied
    metrics["delayed_press"] = denied
    assert not any(op.state()["robot"]["command"])
    ws, grant = remote.runner.run(supervisor(remote))
    s, params = prepare(op)
    deadline = time.monotonic()+5
    while not (s["teleop"]["active"] and s["robot"]["vx"] > 0 and any(s["robot"]["command"])):
        assert time.monotonic() < deadline
        op.manual(s, frame_step=s["camera"]["step"], **params)
        s = op.state()
    return s, revoke(remote, ws, grant)


def supported(s):
    # The M1 navigation-ready bit stays false while localization is lost.
    # Check the independent physical stop, cancellation and the terminal latch.
    nav, robot = s["nav2"], s["robot"]
    physics = nav["physics"]
    return (nav["motion_stopped"] and not nav["active"] and not nav["goal"]
            and physics["terminal"] and physics["stopped"] and physics["feedback_axes"] == 12
            and not physics["fault"] and physics["state"] == "SUPPORTED"
            and robot["speed"] < .02 and abs(robot["angular_speed"]) < .05
            and not any(robot["command"]) and not any(robot[k] for k in ("vx", "vy", "wz")))


def interrupt(op, directory, fault, metrics):
    campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
    op.result.update(station=campus.station, polls=[], samples=[], requests=[], reports=[], keys=[])
    run = op.result["run_id"] = op.start(campus)
    remote = op.remote
    if fault == "manual":
        state, action = manual(op, run, metrics)
    elif fault == "position":
        state = op.wait(lambda x: (x.get("recovery") or {}).get("stage") == "CONFIRM", 35)
        old = op.held_at(state, "CONFIRM")["token"]
        assert old
        action = restart(remote)
    elif fault == "auto":
        state = op.wait(lambda x: x["phase"] == "NAV" and x["robot"]["vx"] > 0
                        and any(x["robot"]["command"]), 8)
        action = restart(remote)
    else:
        raise ValueError("unknown interruption")
    assert state["run_id"] == run
    metrics.update(fault=fault, trigger_step=round(state["nav2"]["clock_s"]*50))
    remote.runner.run(action)
    denied = op.api("heartbeat", {"seq": op.seq+1, "ticket": state["session"]["ticket"]}, expect=(403,))
    assert denied
    op.token = ""
    s = op.wait(lambda x: not x["session"]["owner"] and supported(x)
                and x["phase"] == "HELD", 25, renew=False)
    assert s["run_id"] == run and not s["nav2"]["goal"] and not s["teleop"]["generation"]
    metrics.update(stopped_step=round(s["nav2"]["clock_s"]*50), stale_denied=True)
    # A new login can observe the hold but it cannot revive the retired boot.
    op.token = op.api("claim", {"operator": "M48 reconnect"})["token"]
    op.beat = 0.
    s = op.state()
    assert s["session"]["mine"] and not s["nav2"]["ready"]
    assert s["nav2"]["reason"] == "SIM_RESTART_REQUIRED"
    if fault == "position":
        assert s["recovery"]["stage"] == "SEARCHING" and not s["recovery"]["token"]
        assert op.reject("confirm_position", token=old) == "POSITION_CHANGED"
        metrics["old_position_denied"] = True
    start = time.monotonic()
    while time.monotonic()-start < 1.:
        s = op.state()
        assert s["phase"] == s["queue_state"] == "HELD" and s["run_id"] == run
        assert not s["nav2"]["active"] and not s["nav2"]["goal"] and not s["teleop"]["generation"]
        assert supported(s) and not s["nav2"]["ready"]
        time.sleep(.05)
    report = op.api("report/"+run)
    assert report["run"]["id"] == run and report["run"]["status"] == "HELD"
    metrics.update(final_step=round(s["nav2"]["clock_s"]*50), outcome="HELD")
    op.result.update(passed=True, reports=[report])
