# SPDX-License-Identifier: Apache-2.0
"""Offline adapter tests. The campus runner supplies the actual M1 diagnostics."""
import json
from types import SimpleNamespace as Obj

import pytest

from localization_trial import LARGE_M, MISMATCH, SMALL_M, LocalizationTrial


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
