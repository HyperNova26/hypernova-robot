# SPDX-License-Identifier: Apache-2.0
"""Grant expiry, motion suppression and state servicing during a lost lease."""
from collections import deque
import math
from types import SimpleNamespace as Fields

import pytest

from hn_patrol.velocity_lease import VelocityLease
from state_service import PROFILE, top_up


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


@pytest.mark.parametrize("previous,current,mode", [
    ((.45, 0., .1), (.38, 0., -.1), 1),
    ((0., 0., .6), (0., 0., .5), 1),
    ((0., 0., -.6), (0., 0., -.5), 1),
    ((0., 0., .6), (0., 0., -.6), 1),
    ((0., 0., .6), (.45, 0., .1), 1),
    ((.45, 0., .1), (0., 0., .6), 1),
    ((0., 0., .6), (0., 0., 0.), 1),
    ((0., 0., .6), (0., .3, .5), 1),
    ((0., 0., .6), (0., 0., .5), 2),
])
def test_partial_dds_pair_never_waits_or_resumes_same_grant(previous, current, mode):
    from hn_patrol.velocity_lease import sample_once

    zero = (0., 0., 0.)
    nav = Fields(reads=0)

    def read():
        nav.reads += 1
        # Twist arrives before its lease. The first read authorizes nothing.
        nav.sampled_decision = dict(velocity=previous if nav.reads == 1 else current, twist=current,
                                    retired=False, mode=mode, seq=6+nav.reads, issued_ms=1020, received_ms=1028)
        return (zero if nav.reads == 1 else current, 1029+nav.reads, 1020, 1100, 2)

    nav.command_with_generation = read
    sample, fault = sample_once(nav, 6)
    assert sample[0] == zero and nav.reads == 1
    assert fault == ("MOTION_INPUT_GAP" if any(current) else "")


EXPIRED = "MOTION_LEASE_EXPIRED"


class LeaseTrial:
    """One opt-in SIM session. A latched fault requires a new session."""

    def __init__(self):
        self.fault = ""
        self._watch = None
        self._last_ms = -1
        self._deadline = 0
        self._sample = None

    def check(self, command, now, issued, expires, generation, *, retired, active_generation,
              goal_id, zero_grant=False):
        """Use one atomic receiver sample and the matching live AUTO intent.

        Pass active_generation=0 when disconnected, canceled, changing goals,
        unhealthy or vetoed elsewhere. A fresh zero Motion disarms the watch.
        A zero *output* alone does not: either half of a DDS pair may arrive first.
        """
        if not math.isfinite(now) or now < self._last_ms or now < 0:
            raise ValueError("nonmonotonic SIM receiver sample")
        self._last_ms = now
        if not (issued == expires == 0 or 0 < issued <= now and issued < expires <= issued + 80):
            raise ValueError("invalid original SIM lease")
        moving = any(command)
        if moving and (not issued or now >= expires or retired or zero_grant or not generation):
            raise ValueError("receiver returned an unleased velocity")
        self._deadline = expires if moving else 0
        owner = (generation, goal_id) if generation == active_generation > 0 and goal_id else None
        if not self.fault:
            if owner != self._watch or zero_grant:
                self._watch = None
            if owner and moving:
                self._watch = owner
            elif self._watch and expires and now >= expires:
                # An intervening valid renewal may never have been sampled by
                # physics. The receiver remembers the final admitted deadline
                # across retirement and rejects all later same-generation grants.
                self.fault = EXPIRED
            elif retired:
                # Explicit withdrawal before expiry is not a timeout.
                self._watch = None
        self._sample = dict(lease_nav_generation=active_generation, lease_zero_grant=bool(zero_grant),
                            lease_watched=bool(owner and owner == self._watch), lease_latched=bool(self.fault))
        return self.fault

    def latch_at_use(self, now_ns):
        """M19: the original moving grant expired between sampling and integration."""
        if (not self.may_move or not self._deadline or type(now_ns) is not int
                or now_ns < self._deadline * 1_000_000):
            raise ValueError("no expired moving grant at use")
        self.fault = EXPIRED
        self._sample["lease_latched"] = True

    def sample(self):
        """Attach the pre-integration snapshot to this tick, even on a veto."""
        if self._sample is None:
            raise RuntimeError("missing M14 receiver sample")
        return self._sample.copy()

    @property
    def may_move(self):
        """The receiver's grant cannot outlive the corresponding live AUTO intent."""
        return bool(self._sample and self._sample["lease_watched"] and not self.fault)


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


class Executor:
    """One pending item or an empty return per nonblocking poll."""

    def __init__(self, *pending, cost_ns=50_000):
        self.pending = deque(pending)
        self.cost = cost_ns
        self.now = 1_020_000_000
        self.calls = 0

    def poll(self):
        self.calls += 1
        self.now += self.cost
        if self.pending:
            self.pending.popleft()()

    def service(self, prior):
        return top_up(self.poll, prior, clock=lambda: self.now)


@pytest.mark.parametrize("prior,extra", [(0, 6), (1, 5), (5, 1), (6, 0), (12, 0)])
def test_attempts_bounded_even_on_empty_queue_and_frozen_clock(prior, extra):
    executor = Executor(cost_ns=0)
    row = executor.service(prior)
    assert PROFILE == dict(min_spins=6, budget_ns=1_000_000)
    assert executor.calls == extra
    assert row == dict(prior=prior, polls=extra, start_ns=executor.now, end_ns=executor.now,
                       budget_hit=False)


@pytest.mark.parametrize("cost,polls", [(250_000, 4), (400_000, 3), (1_200_000, 1)])
def test_no_extra_poll_after_budget_even_with_backlog(cost, polls):
    processed = []
    executor = Executor(*(lambda i=i: processed.append(i) for i in range(20)), cost_ns=cost)
    row = executor.service(0)
    assert row["budget_hit"] and row["polls"] == polls
    assert row["end_ns"]-row["start_ns"] == cost*polls
    assert processed == list(range(polls)) and len(executor.pending) == 20-polls


def test_late_cycle_processes_queued_stop_and_cannot_revive_retired_generation():
    lease = VelocityLease(41)
    lease.observe(decision(), 1001)
    assert lease.permits(SPEED, 1010, 1019)
    observed = []
    stop = decision(seq=2, issued_ms=1010, active=False, mode=0)
    replay = decision(seq=3, issued_ms=1015)
    executor = Executor(lambda: observed.append("robot"), lambda: observed.append("diag"),
                        lambda: lease.observe(stop, executor.now/1e6),
                        lambda: lease.observe(replay, executor.now/1e6),
                        lambda: observed.append("feedback"), lambda: observed.append("next"))
    row = executor.service(1)
    assert row["polls"] == 5 and not row["budget_hit"]
    assert observed == ["robot", "diag", "feedback"] and len(executor.pending) == 1
    assert lease.retired and not lease.permits(SPEED, 1020, executor.now/1e6)


def test_polling_cannot_extend_expiring_grant_or_make_old_source_fresh():
    lease = VelocityLease(41)
    msg = decision(expires_ms=1021)
    last = []
    executor = Executor(lambda: lease.observe(msg, executor.now/1e6),
                        lambda: last.append(msg.issued_ms), cost_ns=250_000)
    row = executor.service(0)
    assert row["budget_hit"] and last == [1000]
    assert lease.issued == 1000 and lease.expires == executor.now/1e6 == 1021
    assert not lease.permits(SPEED, 1020.5, executor.now/1e6)
    # A different receiver seeing its first decision cannot re-date it either.
    fresh = VelocityLease(41)
    old = decision(issued_ms=900, expires_ms=980)
    queued = Executor(lambda: fresh.observe(old, queued.now/1e6))
    queued.service(1)
    assert old.issued_ms == 900 and queued.now/1e6-old.issued_ms >= 120
    assert fresh.retired and not fresh.permits(SPEED, 1020, queued.now/1e6)


@pytest.mark.parametrize("prior", [-1, 1.5, True])
def test_invalid_prior_fails_before_poll(prior):
    executor = Executor()
    with pytest.raises(ValueError, match="count"):
        executor.service(prior)
    assert executor.calls == 0


def test_faults_are_visible_and_abort_the_batch():
    def broken():
        raise RuntimeError("executor failed")

    executor = Executor(broken)
    with pytest.raises(RuntimeError, match="executor failed"):
        executor.service(0)
    assert executor.calls == 1
    with pytest.raises(ValueError, match="monotonic"):
        Executor(cost_ns=-1).service(1)
