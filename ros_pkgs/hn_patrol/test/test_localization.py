# SPDX-License-Identifier: Apache-2.0
"""Sensor-only positioning, gyro faults and localization diagnostics."""
import json
from types import SimpleNamespace as Obj

import numpy as np
import pytest

from hn_patrol.inspection import classify_panel
from hn_patrol.localization import ANGLES, BEAMS, RANGE_M, ScanLocalizer
from hn_patrol.perception import Perception
from hn_patrol.route import CampusMap
from localization_trial import LARGE_M, LocalizationTrial, MISMATCH, SMALL_M
from sensor_plant import SensorRig, dock_prior
from sensor_trial import GyroNoise


@pytest.fixture
def walls():
    grid = np.full((201, 241), 254, np.uint8)
    grid[120:123, 63:170] = 0
    grid[90:146, 76:80] = 0
    return CampusMap(grid, np.ones_like(grid, dtype=bool), [-10.05, -10.05, 0.], [0., 0.], {})


def test_prior_cannot_authorize_motion_before_first_fix():
    p = Perception(CampusMap.synthetic(), [0., 0., 0.])
    p.measure(.02, (0., 0., 0.), [RANGE_M]*BEAMS)
    status = p.status(.02)
    assert not status["ready"] and status["speed_scale"] == 0.
    assert status["reason"] == "LOCALIZATION_ACQUIRING"


def test_unmapped_actor_alone_is_not_static_map_loss():
    p = Perception(CampusMap.synthetic(), [0., 0., 0.])
    ranges = np.where(abs(ANGLES) < .25, .65, RANGE_M)
    for step in range(1, 40):
        p.measure(step/50, (0., 0., 0.), ranges if step % 5 == 1 else None)
        assert p.status(step/50)["reason"] == "OBSTACLE_BLOCKED"
    assert p.localizer.mismatches == 0


def test_clear_rays_through_visible_wall_are_not_a_missing_scan(walls):
    rig = SensorRig(walls, "patrol", None)
    p = rig.estimator
    rig.measure(1, (0., 0., 0.))
    assert p.status(.02)["mode"] == "TRACKING"
    for k in range(2, 17):
        p.measure(k/50, (0., 0., 0.), [RANGE_M]*BEAMS if k % 5 == 1 else None)
    assert p.status(.32)["reason"] == "LOCALIZATION_LOST"
    assert not p.resume(.32, stopped=True)


@pytest.mark.parametrize("twist", [None, (0, 0), (None, 0, 0), (True, 0, 0), (float("nan"), 0, 0),
                                   (0., float("inf"), 0.), (0., 0., 5.), (1.2, 1.2, 0.), [[0], 0, 0]])
def test_bad_motion_measurement_cannot_recover_silently(walls, twist):
    loc = ScanLocalizer(walls, dock_prior(walls))
    loc.predict(.02, twist)
    loc.predict(.04, (0., 0., 0.))
    assert loc.mode == "LOST"


@pytest.mark.parametrize("t", [.02, .01, .10, float("nan")])
def test_clock_stall_rewind_and_gap(walls, t):
    loc = ScanLocalizer(walls, dock_prior(walls))
    loc.predict(.02, (0., 0., 0.))
    loc.predict(t, (0., 0., 0.))
    assert loc.mode == "LOST"


@pytest.mark.parametrize("speed,step", [(0., 900), (1., 251)])
def test_dead_reckoning_budget_is_bounded_by_time_and_distance(walls, speed, step):
    loc = ScanLocalizer(walls, dock_prior(walls))
    for k in range(1, step+1):
        loc.predict(k/50, (speed, 0., 0.))
    assert loc.mode == "LOST"


def test_sim_targets_are_fixed_to_the_map_and_unmodelled_targets_are_unknown(walls):
    rig = SensorRig(walls, "patrol", None)
    a, b = walls.demo_points()[0]
    assert classify_panel(rig.capture(a["x"], a["y"]))["result"] == "NORMAL"
    assert classify_panel(rig.capture(b["x"], b["y"]))["result"] == "INCIDENT"
    assert classify_panel(rig.capture(1., 1.))["reason"] == "MISSING"


@pytest.fixture
def nav(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "17")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.delenv("ROS_STATIC_PEERS", raising=False)
    sent = []
    writer = Obj(topic_name="/localization/odometry", publish=sent.append)
    return Obj(_node=Obj(get_name=lambda: "hn_sim_nav"), _loc_odom=writer,
               _tf=object(), _odom=object(), sent=sent)


def message(k):
    return Obj(header=Obj(frame_id="pair360_map", stamp=Obj(sec=7, nanosec=k * 20_000_000)),
               child_frame_id="mlx_lidar", twist=(.1, 0., 0.),
               pose=Obj(pose=Obj(position=Obj(x=-48.46, y=119.61, z=.42), orientation=(0., 0., 0., 1.))))


def diagnostic(k, reason):
    ready = reason == "READY"
    return dict(reason=reason, POSE_PAIR_stamp_ns=str(7_000_000_000 + k * 20_000_000),
                POSE_PAIR="INVALID" if reason == MISMATCH else "CURRENT",
                LOCALIZATION="CURRENT", LIDAR_POSE="CURRENT", BODY_TF="CURRENT",
                localization_status="1", held="false" if ready else "true",
                hold_cause="" if ready else MISMATCH, auto_eligible="true" if ready else "false",
                teleop_eligible="true" if ready else "false")


def test_bias_only_changes_the_published_lidar_x(nav):
    writer, tf, odom = nav._loc_odom, nav._tf, nav._odom
    trial = LocalizationTrial(nav)
    trial.set_bias(LARGE_M)
    sample = message(1)
    nav._loc_odom.publish(sample)
    expected = message(1)
    expected.pose.pose.position.x += LARGE_M
    assert nav.sent == [expected] and sample == message(1)
    assert nav._tf is tf and nav._odom is odom
    with pytest.raises(ValueError):
        LocalizationTrial(nav)
    trial.close()
    trial.close()
    assert nav._loc_odom is writer
    nav._loc_odom.publish(message(2))
    assert nav.sent[-1] == message(2)


def test_observation_matches_injected_stamp_even_if_bias_already_changed(nav):
    trial = LocalizationTrial(nav)
    nav._loc_odom.publish(message(0))
    trial.set_bias(SMALL_M)
    nav._loc_odom.publish(message(1))
    trial.observe(diagnostic(0, "READY"))
    assert trial.evidence()["small"] is None
    trial.set_bias(LARGE_M)
    nav._loc_odom.publish(message(2))
    trial.observe(diagnostic(1, "READY"))
    trial.set_bias(0.)
    nav._loc_odom.publish(message(3))
    trial.observe(diagnostic(2, MISMATCH))
    trial.observe(diagnostic(3, "HELD"))
    proof = trial.verify()
    assert json.loads(json.dumps(proof, allow_nan=False)) == proof
    assert proof["published"] == dict(small=1, large=1, restored=1)
    assert 0 < proof["small"]["bias_m"] < proof["m1_tolerance_m"] < proof["large"]["bias_m"]
    assert proof["restored"]["bias_m"] == 0. and proof["restored"]["held"]
    assert not proof["restored"]["auto_eligible"]
    # One HELD report cannot conceal a later automatic release.
    nav._loc_odom.publish(message(4))
    trial.observe(diagnostic(4, "READY"))
    with pytest.raises(AssertionError, match="re-enabled"):
        trial.verify()


@pytest.mark.parametrize("bad", [
    {"POSE_PAIR_stamp_ns": "1"}, {"POSE_PAIR": "CURRENT"}, {"localization_status": "3"},
    {"LIDAR_POSE": "STALE"}, {"reason": "LOCALIZATION_LOST"}, {"hold_cause": "CLOCK_STALE"},
    {"auto_eligible": "true"}, {"teleop_eligible": "true"}, {"held": "false"},
])
def test_stale_or_unrelated_diagnostics_do_not_prove_mismatch(nav, bad):
    trial = LocalizationTrial(nav)
    for k, (bias, reason) in enumerate(((SMALL_M, "READY"), (LARGE_M, MISMATCH), (0., "HELD"))):
        trial.set_bias(bias)
        nav._loc_odom.publish(message(k))
        trial.observe(diagnostic(k, reason) | (bad if k == 1 else {}))
    assert trial.evidence()["large"] is None
    with pytest.raises(AssertionError):
        trial.verify()


def test_invalid_or_repeated_sample_never_sent(nav):
    trial = LocalizationTrial(nav)
    for bad in (float("nan"), 1., True):
        with pytest.raises(ValueError):
            trial.set_bias(bad)
    nav._loc_odom.publish(message(1))
    bad = message(2)
    bad.child_frame_id = "trunk"
    for msg in (bad, message(1), message(0)):
        with pytest.raises(ValueError):
            nav._loc_odom.publish(msg)
    assert nav.sent == [message(1)]


@pytest.mark.parametrize("key,value", [("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
                                       ("ROS_STATIC_PEERS", "peer"), ("ROS_DOMAIN_ID", "0")])
def test_isolated_sim_required(nav, monkeypatch, key, value):
    monkeypatch.setenv(key, value)
    with pytest.raises(ValueError):
        LocalizationTrial(nav)


def test_gyro_is_an_independent_actor_input_without_changing_truth():
    # A view stands in for a body-rate slice of the simulator's velocity array.
    truth = np.arange(6, dtype=float)
    state = dict(base_ang_vel_b=truth[3:], base_lin_vel_b=truth[:3])
    gyro = GyroNoise(.03, 13)
    sample = gyro.sample(state)
    first = gyro.last
    np.testing.assert_allclose(first, [.05480269679872269, -.09, .028741919259265405],
                               rtol=0, atol=1e-15)
    assert sample is not state and sample["base_lin_vel_b"] is state["base_lin_vel_b"]
    np.testing.assert_array_equal(sample["base_ang_vel_b"], truth[3:] + first)
    sample["base_ang_vel_b"][:] = 0.
    gyro.sample(state)
    np.testing.assert_array_equal(truth, np.arange(6))
    assert first[1] == -.09 and not np.shares_memory(first, gyro.last)


@pytest.mark.parametrize("seed", [13, 37])
@pytest.mark.parametrize("sigma", [0., .03])
def test_recording_after_warmup_matches_offline_generator(seed, sigma, tmp_path):
    gyro = GyroNoise(sigma, seed)
    state = dict(base_ang_vel_b=[.2, -.1, 0.])
    warmup, n = 181, 1024
    rows = []
    for k in range(warmup+n):
        sample = gyro.sample(state)
        if not sigma:
            np.testing.assert_array_equal(sample["base_ang_vel_b"], state["base_ang_vel_b"])
        if k >= warmup:
            rows.append(gyro.last)
    path = tmp_path / "trace.npz"
    np.savez_compressed(path, noise=rows)
    with np.load(path, allow_pickle=False) as saved:
        noise = saved["noise"]
    before = noise.copy()
    result = GyroNoise(sigma, seed).verify(noise, warmup)
    assert json.loads(json.dumps(result, allow_nan=False)) == result == gyro.verify(noise, warmup)
    assert result["samples"] == n and result["sequence_match"]
    np.testing.assert_array_equal(noise, before)
    independent = np.random.Generator(np.random.PCG64(seed)).standard_normal((warmup+n+1, 3))
    expected = np.clip(independent, -3., 3.) * sigma
    np.testing.assert_array_equal(noise, expected[warmup:-1])
    assert result["peak_abs_rad_s"] == 3*sigma
    assert result["clipped_axes"] == (np.count_nonzero(abs(independent[warmup:-1]) > 3.) if sigma else 0)
    gyro.sample(state)
    np.testing.assert_array_equal(gyro.last, expected[-1])


def test_misaligned_seed_offset_or_sample_is_rejected():
    trial = GyroNoise(.03, 13)
    values = np.random.default_rng(13).normal(0., .03, (5, 3)).clip(-.09, .09)[1:]
    for other, warmup in ((GyroNoise(.03, 37), 1), (trial, 0), (GyroNoise(0., 13), 1)):
        with pytest.raises(ValueError, match="sequence mismatch"):
            other.verify(values, warmup)
    values[2, 1] = np.nextafter(values[2, 1], 0.)
    with pytest.raises(ValueError, match="sequence mismatch"):
        trial.verify(values, 1)


@pytest.mark.parametrize("sigma,seed", [(.01, 13), (True, 13), (float("nan"), 13), (.03, 0), (.03, 13.)])
def test_only_fixed_sim_conditions(sigma, seed):
    with pytest.raises(ValueError):
        GyroNoise(sigma, seed)


def test_invalid_input_does_not_consume_a_sample():
    trial = GyroNoise(.03, 13)
    for bad in (None, [1., 2.], [1., 0., np.nan], ["0"]*3):
        with pytest.raises(ValueError):
            trial.sample(dict(base_ang_vel_b=bad))
    trial.sample(dict(base_ang_vel_b=[0.]*3))
    trial.verify([trial.last], 0)
    for noise, warmup in (([], 0), (np.zeros((2, 1)), 0), ([[np.inf]*3], 0),
                          ([trial.last], -1), ([trial.last], False), ([trial.last], 5001)):
        with pytest.raises(ValueError):
            trial.verify(noise, warmup)
