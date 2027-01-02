# SPDX-License-Identifier: Apache-2.0
"""Bounded SIM reception, receive cadence and costmap handoff to the control loop."""
from concurrent.futures import ThreadPoolExecutor
from queue import Queue, SimpleQueue
from threading import Event, get_ident
from types import SimpleNamespace

import pytest

from campus_runtime import CampusMonitor
from hn_patrol.campus_guard import CampusGuard
from hn_patrol.sim_receive import Inbox
from hn_patrol.velocity_lease import sample_once
from receive_cadence import Cadence
from test_campus_guard import NS, grid, writer

# Register the adapter fixture and the grid fixtures used by the monitor.
from test_control import adapters
from test_route import bundle, terrain_case


class Executor:
    def __init__(self):
        self.tasks = Queue()
        self.context = SimpleNamespace(ok=lambda: True)
        self.nodes = []
        self.stopped = False

    def add_node(self, node):
        self.nodes.append(node)

    def spin_once(self, timeout_sec):
        self.tasks.get(timeout=2)()

    def wake(self):
        self.tasks.put(lambda: None)

    def remove_node(self, node):
        self.nodes.remove(node)

    def shutdown(self):
        assert not self.nodes
        self.stopped = True


def test_slow_receiver_does_not_hold_control_or_mutate_owner():
    inbox, executor = Inbox(), Executor()
    entered, allow, done = Event(), Event(), Event()
    owner, calls = get_ident(), []

    def slow():
        assert get_ident() != owner
        entered.set()
        assert allow.wait(2)
        inbox.put(lambda: calls.append(get_ident()))
        done.set()

    inbox._start(object(), executor)
    try:
        executor.tasks.put(slow)
        assert entered.wait(2)
        assert inbox.drain() == 0
        allow.set()
        assert done.wait(2) and not calls
        assert inbox.drain() == 1 and calls == [owner]
    finally:
        allow.set()
        inbox.close()
    assert not inbox.failure and executor.stopped
    inbox.close()
    with pytest.raises(RuntimeError):
        inbox._start(object(), Executor())


def test_batch_is_fifo_and_new_arrivals_wait_for_next_tick(monkeypatch):
    inbox, calls = Inbox(), []
    stamps = iter((184, 912))
    monkeypatch.setattr("time.monotonic_ns", lambda: next(stamps))

    def apply(value, ns):
        calls.append((value, ns))
        if value == 1:
            inbox.put(calls.append, "later")

    receive = inbox.stamped(apply)
    receive(1)
    receive(2)
    assert inbox.drain() == 2 and calls == [(1, 184), (2, 912)]
    assert inbox.drain() == 1 and calls[-1] == "later"


def test_overflow_is_latched_and_does_not_overwrite_earlier_messages():
    inbox, calls = Inbox(1), []
    inbox.put(calls.append, "stop")
    inbox.put(calls.append, "go")
    assert inbox.failure == "overflow"
    assert inbox.drain() == 1 and calls == ["stop"]
    inbox.put(calls.append, "go")
    assert inbox.failure and not inbox.drain()


def test_executor_failure_is_latched_before_exit():
    inbox, executor = Inbox(), Executor()
    executor.tasks.put(lambda: 1/0)
    inbox._start(object(), executor)
    inbox._thread.join(timeout=2)
    assert inbox.failure == "ZeroDivisionError"
    inbox.close()
    assert executor.stopped


@pytest.mark.parametrize("seq, cmd, twist, expected", [
    (42, .5, .5, "MOTION_INPUT_GAP"), (41, .5, .5, "MOTION_INPUT_GAP"),
    (43, 0., .45, "MOTION_INPUT_GAP"), (43, .5, .5, ""), (42, 0., 0., ""),
])
def test_late_snapshot_never_polls_or_renews(monkeypatch, seq, cmd, twist, expected):
    monkeypatch.setattr("time.sleep", lambda *_: pytest.fail("blocked the control tick"))
    decision = dict(seq=seq, mode=1, velocity=(.5, 0, 0), twist=(twist, 0, 0), retired=False,
                    issued_ms=100, received_ms=101)
    sample = (cmd, 0., 0.), 119, 100, 150, 8
    nav = SimpleNamespace(sampled_decision=decision, command_with_generation=iter([sample]).__next__)
    trace = {}
    assert sample_once(nav, 42, trace=trace) == (sample, expected)
    assert trace["first_seq"] == seq and trace["retries"] == trace["pair_retries"] == 0


def test_overflow_after_sampling_vetoes_final_dispatch(adapters):
    from threading import Lock
    from hn_patrol.velocity_lease import VelocityLease
    from test_lease_status import decision
    _, receiver = adapters
    nav = object.__new__(receiver)
    nav._lock, nav._closed = Lock(), False
    nav.lease, nav.inbox = VelocityLease(41), Inbox(1)
    nav.lease.observe(decision(), 1001)
    lease = nav.lease
    sample = dict(run_id=lease.run_id, generation=lease.generation, mode=lease.mode, seq=lease.seq)
    assert lease.velocity and not lease.retired
    nav.inbox.put(bool, 1)
    nav.inbox.put(bool, 2)
    with pytest.raises(ValueError, match="REVOKED"):
        nav.commit_motion(sample, lambda *_: pytest.fail("dispatched despite overflow"))


def test_delayed_observations_keep_original_receipt_times(adapters):
    driver, _ = adapters
    d = object.__new__(driver)
    d.run, d.motion = 41, SimpleNamespace(seq=1)
    d.gen, d.canceling, d.feedback_count, d.goal = 7, False, 0, True
    inbox = Inbox()
    inbox.put(d._robot, object(), 110_999_999)
    inbox.put(d._decision, SimpleNamespace(run_id=41, seq=2), 114_999_999)
    feedback = SimpleNamespace(feedback=SimpleNamespace(distance_to_goal=1., speed=.5))
    inbox.put(d._feedback, 7, feedback, 120_999_999)
    inbox.drain()
    assert (d.observed, d.decision_received_ns, d.last_feedback) == (110, 114_999_999, 120)


def test_bad_delivery_closes_admission_without_applying_subsequent_updates():
    inbox = Inbox()
    inbox.put(int, "fault")
    inbox.put(pytest.fail, "applied after failure")
    assert inbox.drain() == 0 and inbox.failure == "ValueError"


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


class CostmapInbox:
    def __init__(self):
        self.pending = SimpleQueue()

    def put(self, callback, *args):
        self.pending.put((callback, args))

    def apply(self):
        callback, args = self.pending.get_nowait()
        callback(*args)


@pytest.fixture
def receiver(terrain_case, monkeypatch):
    campus, pixels, _ = terrain_case
    monitor = CampusMonitor.__new__(CampusMonitor)
    monitor.guard = CampusGuard(campus)
    monitor.inputs = SimpleNamespace(freeze=None)
    monitor.received = monitor.last_received_stamp_ns = 0
    monitor.proof = {}
    world = monitor.world = SimpleNamespace(inbox=CostmapInbox(), steps=700, ms=100, endpoint=writer(),
                                            x=campus.station[0], y=campus.station[1])
    monitor._writers = lambda: [world.endpoint]
    monkeypatch.setattr('campus_runtime.time', SimpleNamespace(monotonic_ns=lambda: world.ms * 10**6))
    monkeypatch.setattr('hn_patrol.campus_guard._ms', lambda: world.ms)
    return monitor, world, pixels


def test_control_can_poll_while_receiver_validates_then_install_detached_grid(receiver, monkeypatch):
    monitor, world, pixels = receiver
    monitor.receive(grid(pixels))
    assert monitor.received == monitor.last_received_stamp_ns == 0
    assert monitor.proof == {} and monitor.guard.grid is None
    world.inbox.apply()
    assert monitor.status()['ready']
    before = monitor.proof
    entered, release = Event(), Event()
    owner = get_ident()
    validate = monitor.guard.campus.check_nav2_costmap

    def slow_validate(msg):
        assert get_ident() != owner
        entered.set()
        assert release.wait(5)
        return validate(msg)

    monkeypatch.setattr(monitor.guard.campus, 'check_nav2_costmap', slow_validate)
    pixels[60, 82] = 100
    point = monitor.guard.campus.pixel_to_world((82, 60))
    msg = grid(pixels, 15)
    world.steps, world.ms = 750, 1100
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(monitor.receive, msg)
        try:
            assert entered.wait(5)
            world.steps, world.ms = 751, 1140
            assert monitor.status()['ready'] and monitor.guard.clear(*point)
        finally:
            release.set()
        future.result(timeout=5)
    assert monitor.received == 1 and monitor.last_received_stamp_ns == 14*NS
    assert monitor.proof is before and monitor.guard.clear(*point)
    msg.header.stamp.sec = 16
    msg.data[(100-60)*101+82] = 0
    world.inbox.apply()
    assert monitor.status()['ready'] and monitor.guard.age_ms == 40
    assert monitor.received == 2 and monitor.last_received_stamp_ns == 15*NS
    assert monitor.proof['stamp_ns'] == 15*NS and monitor.guard.grid.header.stamp.sec == 15
    assert not monitor.guard.clear(*point)
    world.ms = 3600
    assert not monitor.guard.clear(*point) and monitor.guard.reason == 'NAV2_COSTMAP_STALE'


@pytest.mark.parametrize('steps,ms,stamp,reason', [
    (700, 2600, 14, 'NAV2_COSTMAP_STALE'),
    (825, 100, 14, 'NAV2_COSTMAP_STALE'),
    (750, 1100, 15, 'NAV2_COSTMAP_STAMP'),
    (699, 100, 14, 'NAV2_CLOCK_INVALID'),
    (700, 99, 14, 'NAV2_CLOCK_INVALID'),
])
def test_delayed_startup_never_refreshes_or_repairs_bad_input(receiver, steps, ms, stamp, reason):
    monitor, world, pixels = receiver
    monitor.receive(grid(pixels, stamp))
    world.steps, world.ms = steps, ms
    world.inbox.apply()
    assert monitor.guard.reason == reason and monitor.guard.grid is None
    assert not monitor.guard.latched and monitor.received == 0


@pytest.mark.parametrize('fault,reason', [
    ('writer', 'NAV2_COSTMAP_WRITER'),
    ('malformed', 'NAV2_COSTMAP_GEOMETRY'),
    ('header', 'NAV2_COSTMAP_INVALID'),
    ('replay', 'NAV2_COSTMAP_REPLAY'),
    ('gap', 'NAV2_COSTMAP_STALE'),
    ('rewind', 'NAV2_CLOCK_INVALID'),
])
def test_fault_remains_latched_even_if_valid_grid_queued_behind_it(receiver, fault, reason):
    monitor, world, pixels = receiver
    monitor.receive(grid(pixels))
    world.inbox.apply()
    world.steps, world.ms = 750, 1100
    msg = grid(pixels, 14 if fault == 'replay' else 15)
    if fault == 'writer':
        world.endpoint = writer(2)
    elif fault == 'malformed':
        msg.header.frame_id = 'odom'
    elif fault == 'header':
        del msg.header
    elif fault == 'gap':
        world.ms = 2600
    elif fault == 'rewind':
        world.ms = 99
    monitor.receive(msg)
    world.endpoint.endpoint_gid[:] = writer().endpoint_gid
    world.steps, world.ms = 800, max(world.ms, 2100)
    monitor.receive(grid(pixels, 16))
    assert not monitor.guard.latched and monitor.received == 1
    world.inbox.apply()
    world.inbox.apply()
    assert monitor.guard.latched and monitor.guard.reason == reason
    assert monitor.received == 1 and monitor.last_received_stamp_ns == 16*NS
    assert monitor.guard.grid is None and not monitor.status()['ready']
