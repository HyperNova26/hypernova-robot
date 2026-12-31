# SPDX-License-Identifier: Apache-2.0
"""M14 lease loss, using the SIM receiver and synthetic monotonic samples only."""
import numpy as np
import pytest

from hn_patrol.velocity_lease import VelocityLease
from lease_trial import EXPIRED, LeaseTrial, verify_lease
from test_velocity_lease import SPEED, decision


ZERO = (0., 0., 0.)


def check(watch, receiver, now, *, active=1, goal="W1", twist=SPEED):
    cmd = twist if receiver.permits(twist, now, now) else ZERO
    return watch.check(cmd, now, receiver.issued, receiver.expires, receiver.generation,
                       retired=receiver.retired, active_generation=active, goal_id=goal,
                       zero_grant=receiver.velocity == ZERO)


@pytest.fixture
def moving():
    watch, receiver = LeaseTrial(), VelocityLease(41)
    receiver.observe(decision(), 1001)
    assert not check(watch, receiver, 1002) and watch.sample()["lease_watched"]
    return watch, receiver


def test_exact_expiry_is_latched_even_if_a_later_packet_arrives_first(moving):
    watch, receiver = moving
    # A missing/mismatched Twist gives zero without proving an intentional stop.
    assert not check(watch, receiver, 1079.99, twist=ZERO)
    assert watch.sample()["lease_watched"]
    receiver.observe(decision(seq=2, issued_ms=1079, expires_ms=1159), 1080)
    assert receiver.retired and receiver.expires == 1080
    assert check(watch, receiver, 1080) == EXPIRED
    assert check(watch, receiver, 1090, active=0, goal=None) == EXPIRED
    receiver.observe(decision(seq=3, generation=2, issued_ms=1100, expires_ms=1180), 1101)
    assert check(watch, receiver, 1101, active=2, goal="W2") == EXPIRED
    assert not watch.sample()["lease_watched"]


def test_expiry_between_sampling_and_use_survives_loss_of_the_goal(moving):
    watch, receiver = moving
    assert not check(watch, receiver, 1079.9)
    with pytest.raises(ValueError):
        watch.latch_at_use(1080_000_000-1)
    watch.latch_at_use(1080_000_000)
    assert watch.fault == EXPIRED and watch.sample()["lease_latched"] and not watch.may_move
    assert check(watch, receiver, 1090, active=0, goal=None) == EXPIRED


def test_unobserved_renewals_and_shortened_grants_use_the_last_real_deadline(moving):
    watch, receiver = moving
    receiver.observe(decision(seq=2, issued_ms=1050, expires_ms=1130), 1055)
    receiver.observe(decision(seq=3, issued_ms=1080, expires_ms=1105), 1081)
    assert not check(watch, receiver, 1090)
    assert not check(watch, receiver, 1104.999)
    assert check(watch, receiver, 1105) == EXPIRED


def test_no_timeout_during_wait_permit_or_before_first_use():
    watch, receiver = LeaseTrial(), VelocityLease(41)
    assert not check(watch, receiver, 900, active=0, goal=None)
    receiver.observe(decision(active=False, expires_ms=1000), 1000)
    assert not check(watch, receiver, 1010)
    receiver.observe(decision(seq=2), 1020)
    assert not check(watch, receiver, 1020, twist=ZERO)
    assert not check(watch, receiver, 1080) and not watch.sample()["lease_latched"]


@pytest.mark.parametrize("active,goal", [(0, "W1"), (2, "W1"), (1, "W2"), (1, None)])
def test_lost_eligibility_does_not_mislabel_an_unrelated_fault(moving, active, goal):
    watch, receiver = moving
    assert not check(watch, receiver, 1079, active=active, goal=goal, twist=ZERO)
    assert not watch.sample()["lease_watched"]
    assert not check(watch, receiver, 1080)


@pytest.mark.parametrize("active", [0, 2])
def test_still_valid_receiver_alone_cannot_move_after_loss_of_auto_intent(moving, active):
    watch, receiver = moving
    assert watch.may_move and receiver.permits(SPEED, 1030, 1030)
    assert not check(watch, receiver, 1030, active=active)
    assert not watch.may_move


@pytest.mark.parametrize("withdraw", [False, True])
def test_intentional_zero_or_early_withdrawal_disarms(moving, withdraw):
    watch, receiver = moving
    msg = decision(seq=2, active=not withdraw, issued_ms=1020, expires_ms=1100)
    msg.twist.linear.x = 0.
    receiver.observe(msg, 1021)
    assert not check(watch, receiver, 1022, twist=ZERO)
    assert not watch.sample()["lease_watched"]
    assert not check(watch, receiver, 1100)


def test_reject_bad_clock_velocity_or_fabricated_extension(moving):
    watch, _ = moving
    for now, expiry, cmd in [(1001, 1080, ZERO), (float("nan"), 1080, ZERO),
                             (1020, 1081, ZERO), (1080, 1080, SPEED)]:
        with pytest.raises(ValueError):
            watch.check(cmd, now, 1000, expiry, 1, active_generation=1, goal_id="W1", retired=False)


@pytest.fixture
def record():
    # The final valid grant arrived after sampling k=1, before enabling the FIFO.
    # First expired tick is 6 (1120 ms). The previous sample's clock was 1100 ms.
    n, held, stop = 50, 6, 40
    ts = 1000 + 20 * np.arange(n)
    watch, receiver = LeaseTrial(), VelocityLease(41)
    receiver.observe(decision(), 1000)
    rows = []
    for i, t in enumerate(ts):
        if i == 2:
            receiver.observe(decision(seq=2, issued_ms=1030, expires_ms=1110), 1031)
        fault = check(watch, receiver, t, active=int(i <= held))
        assert bool(fault) == (i >= held)
        rows.append(dict(**watch.sample(), lease_ms=(t, receiver.issued, receiver.expires),
                         nav_clock=i/50, lease_retired=receiver.retired, lease_generation=1, generation=1,
                         policy_input=ZERO if fault else SPEED, command=ZERO if fault else SPEED,
                         stopped=i >= stop, joint_dwell=i >= stop, velocity=ZERO if fault else SPEED,
                         omega=ZERO, dq=np.zeros(12)))
    actions = ["acquire", "FollowPath", "revoke", "canceled"]
    events = [dict(kind="NAV2", detail=dict(event=event, generation=1, identity=["W1", "sim", 1],
                                            sim_time_s=t)) for event, t in zip(actions, (0., .02, .10, .16))]
    events += [dict(kind="REVOKE", detail=dict(goal_id="W1", reason=EXPIRED)),
               dict(kind="HELD", detail=dict(reason=EXPIRED))]
    report = dict(run=dict(id="sim", attempt=1, status="HELD", reason=EXPIRED), visits=[], events=events)
    trial = dict(conditions=dict(delay_ms=120), delay_after_step=1, start_ns=1033*10**6)
    result = dict(step_count=n, held_step=held, last_reason=EXPIRED, robustness=trial, measured_stop=True,
                  nav_canceling=False, events=actions, nav_actions=1, canceled=1)
    return result, {key: np.asarray([row[key] for row in rows]) for key in rows[0]}, report


def test_reconstruct_immediate_revoke_from_receiver_clock_and_mission(record):
    assert verify_lease(*record) == dict(fault=EXPIRED, generation=1, deadline_ms=1110., held_step=6,
                                         expiry_to_sample_ms=10., stop_step=40)


def test_expiry_at_use_does_not_shift_the_recorded_receiver_retirement(record):
    result, a, report = record
    result.update(freshness={"mode": "edge"}, held_step=5)
    goal = dict(id="W1", name="W1", run_id="sim", attempt=1)
    report["events"].append(dict(kind="GOAL", detail=dict(goal=goal)))
    a["window_request"] = a["policy_input"].copy()
    a["window_ns"] = a["lease_ms"][:, 0]*10**6
    a["done_ns"] = a["window_ns"]+15_000_000
    a["window_ns"][5] = 1110_000_000
    a["policy_input"][5] = a["command"][5] = ZERO
    a["turn_request"] = a["policy_input"].copy()
    a["lease_latched"][5] = True
    report["events"][2]["detail"]["sim_time_s"] = .08
    check = verify_lease(result, a, report)
    assert check["expiry_to_use_ms"] == 0 and check["held_step"] == 5 and check["receiver_step"] == 6
    goal["id"] = "elsewhere"
    with pytest.raises(ValueError, match="interrupted goal"):
        verify_lease(result, a, report)
    goal["id"] = "W1"
    a["window_request"][5] = (999., 0., 0.)
    with pytest.raises(ValueError, match="changed request"):
        verify_lease(result, a, report)
    a["window_request"][5] = SPEED
    a["window_ns"][5] -= 1
    with pytest.raises(ValueError):
        verify_lease(result, a, report)


@pytest.mark.parametrize("key,tick,value", [
    ("lease_nav_generation", 6, 0), ("lease_generation", 7, 2), ("lease_watched", 5, False),
    ("lease_zero_grant", 5, True), ("lease_latched", 5, True), ("lease_latched", 8, False),
    ("lease_retired", 8, False), ("command", 6, .1), ("stopped", 42, False), ("dq", 36, .03),
    ("velocity", 36, .03), ("omega", 36, .06)])
def test_independent_checks_reject_wrong_owner_early_or_late_hold_and_motion(record, key, tick, value):
    record[1][key][tick] = value
    with pytest.raises(ValueError):
        verify_lease(*record)


@pytest.mark.parametrize("defect", ["deferred", "extended", "wrong_goal", "late_revoke", "restarted"])
def test_no_delayed_progress_hold_or_stale_cancellation_can_pass(record, defect):
    result, arrays, report = record
    if defect == "deferred":
        result["held_step"] += 1
    elif defect == "extended":
        arrays["lease_ms"][6:, 2] += 10
    elif defect == "wrong_goal":
        report["events"][3]["detail"]["identity"][0] = "W2"
    elif defect == "late_revoke":
        report["events"][2]["detail"]["sim_time_s"] += .02
    else:
        report["events"].append(dict(kind="REACTIVATED"))
    with pytest.raises(ValueError):
        verify_lease(*record)
