# SPDX-License-Identifier: Apache-2.0
"""Check queue admission, fresh camera input and single-use velocity authorization."""
from contextlib import closing
from types import SimpleNamespace
from uuid import uuid4

import pytest

from hn_gateway.patrol_gateway import PatrolGateway
from hn_gateway.sensor_gateway import SystemGateway
from hn_gateway.sim_teleop import SimTeleop
from hn_gateway.video_gateway import VideoTeleop
from hn_patrol.corridor import CorridorPatrol, DrawnPatrol, drawn_aligned, strip_aligned
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim_mission import drawn_patrol
from hn_patrol.velocity_lease import sample_once
from audits.pilot_audit import telemetry
from sim_models.pilot_camera import Camera, HEIGHT, LIFETIME_MS, WIDTH, render
from teleop_fixture import Rig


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


def test_optical_sample_is_forward_and_has_its_own_clock(monkeypatch):
    camera = Camera((0., 0.))
    monkeypatch.setattr("sim_models.pilot_camera.time.monotonic_ns", lambda: 1_000_000_000)
    assert camera.view(1000) is None
    camera.capture(2, (0.,0.,0.))
    frame = camera.view(1000)
    assert frame["sim_ms"] == 40 and frame["age_ms"] == 0
    camera.capture(4, (1.,0.,0.), frozen=True)
    assert camera.view(1100)["sha256"] == frame["sha256"]
    assert camera.valid(1000+LIFETIME_MS-1)
    assert not camera.valid(1000+LIFETIME_MS) and not camera.valid(999)
    a = render((0.,0.,0.), (0.,0.))
    assert len(a) == WIDTH*HEIGHT*3
    assert a != render((0.,0.,.2), (0.,0.)) != render((1.,0.,0.), (0.,0.))


@pytest.mark.parametrize("step,stamp", [(1,1.), (True,1.), (2,1.205), (2,1.251), (None,1.)])
def test_wrong_stale_or_missing_frame_revokes_motion(step, stamp):
    app = SimpleNamespace(driver=SimpleNamespace(revoke=lambda: None), tickets={}, motion=2.)
    m = VideoTeleop(app)
    m.generation = 7
    m.offer("frame", dict(step=2, fresh=True, captured_ms=1000, lifetime_ms=250))
    with pytest.raises(ValueError, match="CAMERA_EXPIRED"):
        m.handle(dict(pressed=True, ticket="frame", generation=7, frame_step=step),1.,stamp)
    assert not m.generation and not m.viewed and not app.motion


def test_optical_offer_is_one_use_and_never_extends_the_deadman(monkeypatch):
    app = SimpleNamespace(driver=SimpleNamespace(revoke=lambda: None), tickets={}, motion=1.40)
    m = VideoTeleop(app)
    m.generation = 1
    m.offer("receipt", dict(step=2, fresh=True, captured_ms=1000, lifetime_ms=250))
    monkeypatch.setattr(SimTeleop, "handle", lambda *args: {})
    data = dict(ticket="receipt", frame_step=2, pressed=True, generation=1)
    m.handle(data,1.10,1.12)
    assert app.motion == 1.25 and m.viewed == (2,1250)
    with pytest.raises(ValueError):
        m.handle(data,1.10,1.13)
    assert not app.motion and not m.viewed


def test_observation_receipt_is_not_a_new_sensor_sample():
    p = dict(start=100_000_000, end=121_000_000, step=23, pose=[1.,2.,.1], camera=22, digest="h",
             observation=dict(snapshot_ms=105,received_ms=100,age_ms=5,sim_ns=460_000_000,frame="pair360_map"),
             command=[0.,0.,0.])
    rows = [None]*22+[dict(step=23, m1=dict(pose=p["pose"],sim_ns=460_000_000,received_ms=100),
                             applied=p["command"],camera_step=22,camera_hash="h",camera_ms=98)]
    assert telemetry([p],rows)["http_p95_ms"] == 21.
    for edit in (dict(pose=[1.,2.,.2]), dict(digest="replaced"), dict(camera=23), dict(end=104_000_000),
                 dict(observation=dict(p["observation"], age_ms=0))):
        with pytest.raises(ValueError):
            telemetry([dict(p,**edit)],rows)


def test_manual_rejoin_in_both_directions_keeps_the_nose_aligned():
    campus = CampusMap.synthetic()
    for edge in ([[0.,0.],[1.,0.]], [[1.,0.],[0.,0.]]):
        p = dict(original=edge, map_version=campus.version)
        assert strip_aligned(campus,p,(.2,0.,.1))
        assert not strip_aligned(campus,p,(.2,0.,.17))
        assert not strip_aligned(campus,p,(.2,.09,0.))
        assert not strip_aligned(campus,dict(p,map_version="old"),(.2,0.,.1))


def test_misaligned_strip_reentry_predating_overshoot_is_blocked():
    campus = CampusMap.synthetic()
    path = dict(original=[[0.,0.],[1.,.10]], map_version=campus.version)
    assert not strip_aligned(campus, path, (.36, .006, -.122))
    assert strip_aligned(campus, path, (.36, .006, .07))


class Reader:
    def __init__(self, *decisions):
        self.decisions = iter(decisions)
        self.calls = 0

    def command_with_generation(self):
        self.calls += 1
        seq, now, expires, vx = next(self.decisions)
        self.sampled_decision = dict(seq=seq)
        return (vx, 0, 0), now, 100, expires, 7


@pytest.mark.parametrize("seq,velocity", [(43, .25), (43, 0), (42, 0)])
def test_same_grant_is_vetoed_without_reading_a_future_pair(seq, velocity):
    reader = Reader((42, 120, 180, .5), (seq, 121, 180, velocity))
    sample, fault = sample_once(reader, 42)
    assert sample == ((.5, 0, 0), 120, 100, 180, 7)
    assert reader.calls == 1 and fault == "MOTION_INPUT_GAP"


@pytest.mark.parametrize("consumed,expires", [(None, 180), (42, 143), (42, 180), (41, 180)])
def test_no_fabricated_grant_or_lease_extension(consumed, expires):
    reader = Reader((42, 120, expires, .5), (42, 128, expires, .5))
    sample, fault = sample_once(reader, consumed)
    assert sample == ((.5, 0, 0), 120, 100, expires, 7)
    assert reader.calls == 1 and reader.sampled_decision["seq"] == 42
    assert bool(fault) == (consumed == 42)


def test_new_route_is_checked_before_persistence():
    campus = CampusMap.synthetic()
    spec = dict(name="trial", points=[dict(name="A", x=.75, y=.1, original=[[.4, .15]]),
                                     dict(name="B", x=1.5, y=0.)])
    with closing(drawn_patrol(":memory:", campus)) as patrol:
        saved = patrol.command("1", "save", **spec)
        patrol.command("approve", "approve", **saved)
        with pytest.raises(ValueError, match="STATION_REQUIRED"):
            patrol.command("2", "save", **spec, home=[.2, 0.], route_id=saved["route_id"])
        spec["points"][1]["name"] = "A"
        with pytest.raises(ValueError, match="DUPLICATE_WAYPOINT"):
            patrol.command("3", "save", **spec)
        assert patrol._route(saved["route_id"])["token"] == saved["token"]
        assert len(patrol.rows("SELECT id FROM routes")) == 1


def test_drawn_route_gateway_rejects_unconfigured_mission():
    with closing(CorridorPatrol(":memory:", CampusMap.synthetic())) as patrol:
        with pytest.raises(ValueError, match="WRONG_ENVIRONMENT"):
            PatrolGateway(patrol, None)
    with pytest.raises(ValueError, match="INVALID_ROUTE_POLICY"):
        DrawnPatrol(":memory:", CampusMap.synthetic(), plan_detour=None)


def test_rejoin_requires_alignment_and_clear_approach():
    campus = CampusMap.synthetic()
    path = [[0., 0.], [1., .1], [2., 0.]]
    review = dict(path=path, original=path, obstacles=[])
    assert drawn_aligned(campus, review, [0., 0., 0.])
    assert not drawn_aligned(campus, review, [0., 0., 1.])
    assert not drawn_aligned(campus, dict(review, obstacles=[[1., .5, .2]]), [0., 0., 0.])


@pytest.mark.parametrize("now", [105, 119])
def test_fresh_and_late_pairs_go_through_the_same_final_gate(now):
    reader = Reader((42, now, 180, .5), (43, 121, 200, 0))
    sample, fault = sample_once(reader, 41)
    assert sample[0][0] == .5 and not fault and reader.calls == 1


@pytest.mark.parametrize("change", [None, dict(accepted=24), dict(confirmed=22), dict(stop=12),
                                    dict(reason="MOTOR_CRC"), dict(failed_slot=0), dict(brake_answered=4094)])
def test_pre_admission_veto_reports_last_group_and_no_faulty_motor(change):
    from hn_gateway.diagnostics import FaultHistory
    good = dict(valid=True, applied=23, accepted=23, confirmed=23, sample_ms=7100)
    history = FaultHistory("one", "R7", good)
    cut = dict(reason="POLICY_REFUSED", stop=1, failed_slot=255, confirmed=23, accepted=23, detail=0,
               sent=4095, answered=4095, brake_answered=4095)
    observer = dict(source="SIM_OBSERVER", restart_allowed=False, state="PENDING", confirmed=23,
                    accepted=23, brake_axes=12, passive_model=False)
    if change:
        with pytest.raises(ValueError):
            history.observe("one", "R7", 7_130_000, dict(cut, **change), observer)
        return
    assert history.observe("one", "R7", 7_130_000, cut, observer)["support"] == "PENDING"
    fault = history.observe("one", "R7", 7_140_000, cut, dict(observer, state="UNSAFE"))
    assert fault["fault"] == "POLICY_REFUSED" and fault["axes"] == [] and not fault["restart_allowed"]
    assert fault["support"] == "UNSAFE" and fault["accepted"] == fault["confirmed"] == 23


class SplitReader(Reader):
    def __init__(self, *decisions, **first):
        super().__init__(*decisions)
        self.first = dict(mode=1, retired=False, velocity=[-.32, 0., -.49], twist=[-.33, 0., -.5]) | first

    def command_with_generation(self):
        sample = super().command_with_generation()
        if self.calls == 1:
            self.sampled_decision.update(self.first)
        return sample


@pytest.mark.parametrize("fields,gap", [
    (dict(retired=True), False), (dict(velocity=None), False), (dict(twist=[0., 0., 0.]), False),
    (dict(mode=2), True), (dict(twist=[.32, 0., 0.]), True),
    (dict(mode=2, twist=[-.32, 0., -.49], received_ms=99, issued_ms=100), True),
])
def test_stop_and_split_pair_are_distinguished_without_waiting(fields, gap):
    reader = SplitReader((42, 121, 180, 0.), **fields)
    sample, fault = sample_once(reader, 41)
    assert sample[0] == (0., 0, 0) and reader.calls == 1 and bool(fault) == gap


def test_incomplete_auto_pair_cannot_borrow_time_from_a_later_deadline():
    reader = SplitReader((42, 120, 143, 0.), (43, 122, 200, -.33))
    sample, fault = sample_once(reader, 41)
    assert sample == ((0., 0, 0), 120, 100, 143, 7) and reader.calls == 1
    assert fault == "MOTION_INPUT_GAP"
