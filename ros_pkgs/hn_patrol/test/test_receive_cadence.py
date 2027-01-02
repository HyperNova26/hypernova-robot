# SPDX-License-Identifier: Apache-2.0
"""SIM cadence contracts without ROS, devices or wall-clock timing assumptions."""
import pytest

from receive_cadence import Cadence


MS = 1_000_000


class Clock:
    def __init__(self):
        self.now = 1_000_000_000_000_007
        self.sleeps = []

    def sleep(self, seconds):
        delay = round(seconds*1e9)
        assert delay > 0
        self.sleeps.append(delay)
        self.now += delay

    def read(self):
        return self.now


def test_first_release_is_immediate_and_small_overruns_do_not_accumulate():
    clock = Clock()
    cadence = Cadence(clock=clock.read, sleep=clock.sleep)
    origin = clock.now
    assert cadence.wait() == origin and not clock.sleeps
    clock.now += 21*MS
    assert cadence.wait() == origin + 20*MS and cadence.late_ns == MS
    clock.now += 6*MS
    assert cadence.wait() == origin + 40*MS and cadence.late_ns == 0
    assert cadence.next_ns == origin + 60*MS and cadence.skipped == 0
    assert clock.sleeps == [13*MS]


@pytest.mark.parametrize("late,skipped", [(0, 0), (19*MS, 0), (20*MS, 1), (20_000_001*MS, 1_000_000)])
def test_overruns_skip_whole_slots_without_replaying_them(late, skipped):
    clock = Clock()
    cadence = Cadence(clock=clock.read, sleep=clock.sleep)
    first = cadence.wait()
    clock.now += 20*MS + late
    release = cadence.wait()
    assert release == first + (1+skipped)*20*MS and cadence.skipped == skipped
    assert cadence.late_ns == late % (20*MS) and not clock.sleeps
    assert cadence.next_ns > clock.now
    assert cadence.wait() == release + 20*MS
    assert clock.sleeps == [20*MS - late % (20*MS)]


def test_interrupt_and_early_wake_retry_only_the_remaining_time():
    clock = Clock()

    def interrupted(seconds):
        clock.sleeps.append(round(seconds*1e9))
        clock.now += 4*MS
        if len(clock.sleeps) == 1:
            raise InterruptedError

    cadence = Cadence(12*MS, clock.read, interrupted)
    origin = cadence.wait()
    assert cadence.wait() == origin + 12*MS
    assert clock.sleeps == [12*MS, 8*MS, 4*MS]
    assert cadence.skipped == cadence.late_ns == 0


def test_scheduler_oversleep_and_work_overrun_share_one_grid():
    clock = Clock()

    def oversleep(seconds):
        clock.sleep(seconds)
        clock.now += 41*MS

    cadence = Cadence(clock=clock.read, sleep=oversleep)
    origin = cadence.wait()
    assert cadence.wait() == origin + 60*MS
    assert cadence.skipped == 2 and cadence.late_ns == MS
    clock.now += 42*MS
    assert cadence.wait() == origin + 100*MS
    assert cadence.skipped == 3 and cadence.late_ns == 3*MS
    assert cadence.next_ns == origin + 120*MS
    assert clock.sleeps == [20*MS]


def test_clock_rewind_and_shutdown_never_release_a_tick():
    clock = Clock()

    def shutdown(seconds):
        raise KeyboardInterrupt

    cadence = Cadence(clock=clock.read, sleep=shutdown)
    origin = cadence.wait()
    with pytest.raises(KeyboardInterrupt):
        cadence.wait()
    clock.now -= 1
    with pytest.raises(ValueError, match="clock"):
        cadence.wait()
    assert cadence.next_ns == origin + 20*MS and cadence.skipped == 0


@pytest.mark.parametrize("period", [True, 0, -20, 20.0])
def test_reject_invalid_period(period):
    with pytest.raises(ValueError, match="period"):
        Cadence(period)


def test_phase_is_aligned_once_while_stopped():
    clock = Clock()
    cadence = Cadence(clock=clock.read, sleep=clock.sleep)
    now = clock.now
    cadence.align(now-17*MS)
    assert cadence.wait() == now+13*MS
    with pytest.raises(ValueError):
        cadence.align(now)
    assert cadence.wait() == now+33*MS


@pytest.mark.parametrize("delay, skipped", [(10*MS-1, 0), (10*MS, 1), (12*MS, 1), (30*MS, 2)])
def test_late_sample_consumes_its_publication_interval_only_once(delay, skipped):
    clock = Clock()
    cadence = Cadence(clock=clock.read, sleep=clock.sleep)
    cadence.align(clock.now - 10*MS)
    first = cadence.wait()
    clock.now += 20*MS + min(delay, 12*MS)
    assert cadence.wait() == first + 20*MS
    clock.now = first + 20*MS + delay  # Include time spent handing off state.
    cadence.sampled(clock.now)
    assert cadence.skipped == skipped and not clock.sleeps
    assert cadence.wait() == first + (2 + skipped)*20*MS
    assert cadence.wait() == first + (3 + skipped)*20*MS
