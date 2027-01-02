# SPDX-License-Identifier: Apache-2.0
"""M32 web command boundary using the real queue and an in-memory SIM world."""
from contextlib import closing
from types import SimpleNamespace
from uuid import uuid4

import pytest

from hn_gateway.sensor_gateway import SystemGateway
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from test_sim_teleop import Rig


@pytest.fixture
def rig():
    with closing(Patrol(":memory:", CampusMap.synthetic(), mode="SIM", web_nav2=True)) as patrol:
        # Reuse the M24 driver and guard double, replacing its web owner with
        # the physical SIM adapter. No ROS graph, sockets or devices are used.
        r = Rig(patrol)
        r.app.handle("release", r.token, {})
        world = r.world
        world.manual = None
        world.sensors = SimpleNamespace(
            case="complete", estimator=SimpleNamespace(status=lambda _: dict(ready=True, latched=False)),
            routes=[[dict(name="W1", x=1., y=.1)], [dict(name="W2", x=1.1, y=-.05)]])
        world.drive = SimpleNamespace(still=True, event=None, halt=None, fault="", status=lambda: {"board": "R7"})
        world.sensor_stop_confirmed = lambda: world.drive.still
        r.app = SystemGateway(patrol, world)
        r.app.clock = lambda: r.now
        r.token = r.app.handle("claim", body={"operator": "M32 SIM"})["token"]
        yield r


def command(rig, action, **params):
    request = dict(request_id=uuid4().hex, action=action, params=params, ticket=rig.ticket())
    return rig.app.handle("command", rig.token, request)


def test_duplicate_enqueue_does_not_duplicate_or_reorder_jobs(rig):
    expected = []
    for i, points in enumerate(rig.world.sensors.routes):
        saved = command(rig, "save", name=f"Patrol {i}", points=points)
        command(rig, "approve", **saved)
        params = dict(route_id=saved["route_id"], scheduled_at=1000.+5*i,
                      expected_queue_version=rig.state()["queue_version"])
        req = dict(request_id=uuid4().hex, action="enqueue", params=params, ticket=rig.ticket())
        reply = rig.app.handle("command", rig.token, req)
        assert rig.app.handle("command", rig.token, req) == reply
        expected.append((reply["item_id"], saved["route_id"], params["scheduled_at"]))
    assert [(row["id"], row["route_id"], row["scheduled_at"]) for row in rig.state()["queue"]] == expected


@pytest.mark.parametrize("alter", ["home", "waypoint"])
def test_unapproved_route_change_is_rejected_before_save(rig, alter):
    points = rig.world.sensors.routes[0]
    params = dict(points=points, home=[.2, 0.]) if alter == "home" else dict(points=[dict(points[0], x=.8)])
    with pytest.raises(ValueError, match="SIM_FIXED_ROUTE"):
        command(rig, "save", name="unapproved", **params)
    assert not rig.state()["routes"]


@pytest.mark.parametrize("action", ["arm", "resume", "return", "enqueue"])
@pytest.mark.parametrize("fault", ["MOTOR_CRC", ""])
def test_terminal_drive_cannot_be_rearmed(rig, action, fault):
    drive = rig.world.drive
    drive.event, drive.fault = 1000, fault
    params = dict(expected_queue_version=rig.state()["queue_version"])
    if action == "enqueue":
        params["route_id"] = 1
    else:
        params["run_id"] = "closed"
    with pytest.raises(ValueError, match="SIM_RESTART_REQUIRED"):
        command(rig, action, **params)
    assert rig.state()["queue_state"] == "HELD" and not rig.state()["nav2"]["ready"]


@pytest.mark.parametrize("fault", ["MOTOR_CRC", ""])
def test_terminal_drive_rejects_manual_even_with_quiet_feedback(rig, fault):
    rig.world.drive.event, rig.world.drive.fault = 1000, fault
    assert not rig.state()["teleop"]["ready"]
    with pytest.raises(ValueError, match="SIM_RESTART_REQUIRED"):
        rig.prepare()
    assert not rig.driver.gen


def test_clear_scan_and_grid_cannot_hand_control_to_keyboard_before_resume(rig):
    rig.world.campus_monitor.guard = SimpleNamespace(evidence={"stamp_ns": 1_000_000_000})
    rig.world.sensors.estimator = SimpleNamespace(last_scan=1., status=lambda _: dict(
        latched=True, ready=True, clear_s=.5, reason="OBSTACLE_BLOCKED"))
    assert rig.state()["nav2"]["sensors"]["ready"]
    with pytest.raises(ValueError, match="OBSTACLE_BLOCKED"):
        rig.prepare()
    assert not rig.driver.gen and rig.state()["phase"] == "HELD"


def test_forward_generation_cannot_be_reused_after_release(rig):
    generation = rig.moving()
    rig.send(ticket=rig.ticket(), pressed=False, generation=generation)
    rig.driver.teleop_keys.reset_mock()
    with pytest.raises(ValueError, match="TELEOP_GENERATION"):
        rig.press(generation=generation)
    rig.driver.teleop_keys.assert_not_called()
    assert not rig.state()["teleop"]["generation"]


def test_reverse_key_with_valid_velocity_is_rejected_and_revokes_grant(rig):
    rig.arm()
    rig.driver.teleop_keys.reset_mock()
    with pytest.raises(ValueError, match="UNSUPPORTED_MOTION"):
        rig.press(keys="KeyS", vx=-.35)
    rig.driver.teleop_keys.assert_not_called()
    rig.driver.revoke.assert_called_once()
    assert not rig.state()["teleop"]["generation"]
