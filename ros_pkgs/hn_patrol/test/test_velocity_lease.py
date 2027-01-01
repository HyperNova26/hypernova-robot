# SPDX-License-Identifier: Apache-2.0
"""SIM lease boundary tests without ROS or a wall-clock dependency."""
from types import SimpleNamespace as Fields

import pytest

from hn_patrol.velocity_lease import VelocityLease


SPEED = (.45, 0., 0.)


def decision(**changes):
    fields = dict(AUTO=1, TELEOP=2, mode=1, active=True, run_id=41,
                  generation=1, seq=1, issued_ms=1000, expires_ms=1080,
                  twist=Fields(linear=Fields(x=.45, y=0., z=0.), angular=Fields(x=0., y=0., z=0.)))
    return Fields(**(fields | changes))


def test_late_receipt_and_repeated_twist_cannot_extend_short_grant():
    lease = VelocityLease(41)
    lease.observe(decision(expires_ms=1019), 1017)
    assert lease.permits(SPEED, 1018, 1018.9)
    assert not lease.permits(SPEED, 1019, 1019)
    lease.observe(decision(seq=2, issued_ms=1020, expires_ms=1100), 1021)
    assert not lease.permits(SPEED, 1021, 1022)
    lease.observe(decision(seq=3, generation=2, issued_ms=1030, expires_ms=1110), 1031)
    assert lease.permits(SPEED, 1030, 1031)


def test_receipt_after_gap_does_not_bridge_unobserved_expiry():
    lease = VelocityLease(41)
    lease.observe(decision(), 1001)
    lease.observe(decision(seq=2, issued_ms=1079, expires_ms=1159), 1080)
    assert not lease.permits(SPEED, 1080, 1080)


def test_requires_matching_fresh_twist_and_grant_either_arrival_order():
    lease = VelocityLease(41)
    assert not lease.permits(SPEED, 1000, 1000)
    lease.observe(decision(), 1002)
    assert not lease.permits(SPEED, 999.99, 1003)
    assert not lease.permits((.46, 0, 0), 1001, 1003)
    assert lease.permits(SPEED, 1001, 1003)
    assert lease.permits(SPEED, 1004, 1005)


def test_idle_wait_release_and_generation_replay():
    lease = VelocityLease(41)
    lease.observe(decision(active=False, mode=2), 1000)
    assert not lease.permits(SPEED, 1000, 1000)
    lease.observe(decision(seq=2, mode=2), 1001)
    assert lease.permits(SPEED, 1000, 1001)
    lease.observe(decision(seq=3, mode=0, active=False), 1002)
    for invalid in (decision(seq=2, mode=2), decision(seq=4, mode=2), decision(seq=7, run_id=40)):
        lease.observe(invalid, 1003)
        assert not lease.permits(SPEED, 1003, 1003)
    lease.observe(decision(seq=5, generation=2), 1004)
    assert lease.permits(SPEED, 1004, 1004)
    lease.observe(decision(seq=6, generation=2, mode=2), 1005)
    assert not lease.permits(SPEED, 1005, 1005)


@pytest.mark.parametrize("invalid", [
    dict(issued_ms=1004), dict(expires_ms=1003), dict(expires_ms=1081),
    dict(mode=0), dict(mode=3), dict(run_id=42), dict(generation=0), dict(seq=0),
])
def test_invalid_envelopes_are_never_usable(invalid):
    lease = VelocityLease(41)
    lease.observe(decision(**invalid), 1003)
    assert not lease.permits(SPEED, 1005, 1005)


@pytest.mark.parametrize("vx,vy,wz", [(.8, .8, 0.), (0., 0., -1.01), (float("inf"), 0., 0.)])
def test_out_of_range_velocity_is_not_clipped_into_a_grant(vx, vy, wz):
    lease = VelocityLease(41)
    msg = decision()
    msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
    lease.observe(msg, 1001)
    assert not lease.permits((vx, vy, wz), 1001, 1001)


@pytest.mark.parametrize("previous,current,mode,poll", [
    ((.45, 0., .1), (.38, 0., -.1), 1, True),
    ((0., 0., .6), (0., 0., .5), 1, True),
    ((0., 0., -.6), (0., 0., -.5), 1, True),
    ((0., 0., .6), (0., 0., -.6), 1, False),
    ((0., 0., .6), (.45, 0., .1), 1, False),
    ((.45, 0., .1), (0., 0., .6), 1, False),
    ((0., 0., .6), (0., 0., 0.), 1, False),
    ((0., 0., .6), (0., .3, .5), 1, False),
    ((0., 0., .6), (0., 0., .5), 2, False),
])
def test_partial_dds_pair_can_only_wait_for_compatible_auto_update(previous, current, mode, poll):
    from hn_patrol.velocity_lease import sample_after

    zero = (0., 0., 0.)
    nav = Fields(reads=0)

    def read():
        nav.reads += 1
        # Twist arrives before its lease. The first read authorizes nothing.
        nav.sampled_decision = dict(velocity=previous if nav.reads == 1 else current, twist=current,
                                    retired=False, mode=mode, seq=6+nav.reads, issued_ms=1020, received_ms=1028)
        return (zero if nav.reads == 1 else current, 1029+nav.reads, 1020, 1100, 2)

    nav.command_with_generation = read
    assert sample_after(nav, 6)[0] == (current if poll else zero)
    assert nav.reads == (2 if poll else 1)
