# SPDX-License-Identifier: Apache-2.0
"""Small timing, visual feedback and manual recovery checks without ROS or WebDriver."""
from types import SimpleNamespace

import pytest

from hn_gateway.sim_teleop import SimTeleop
from hn_gateway.video_gateway import VideoTeleop
from hn_patrol.corridor import strip_aligned as aligned
from hn_patrol.route import CampusMap
from m33_audit import telemetry
from m33_camera import Camera, HEIGHT, LIFETIME_MS, WIDTH, render


def test_optical_sample_is_forward_and_has_its_own_clock(monkeypatch):
    camera = Camera((0., 0.))
    monkeypatch.setattr("m33_camera.time.monotonic_ns", lambda: 1_000_000_000)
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
        assert aligned(campus,p,(.2,0.,.1))
        assert not aligned(campus,p,(.2,0.,.17))
        assert not aligned(campus,p,(.2,.09,0.))
        assert not aligned(campus,dict(p,map_version="old"),(.2,0.,.1))


def test_misaligned_strip_reentry_predating_overshoot_is_blocked():
    campus = CampusMap.synthetic()
    path = dict(original=[[0.,0.],[1.,.10]], map_version=campus.version)
    assert not aligned(campus, path, (.36, .006, -.122))
    assert aligned(campus, path, (.36, .006, .07))
