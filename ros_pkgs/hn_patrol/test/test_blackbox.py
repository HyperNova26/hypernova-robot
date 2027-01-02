# SPDX-License-Identifier: Apache-2.0
"""Mission ownership, confirmed feedback and ordered SIM recording."""
from contextlib import closing
from functools import partial
import json
import multiprocessing as mp
from queue import Full
import sqlite3
import struct
from threading import Event
from types import SimpleNamespace

import numpy as np
import pytest

from hn_patrol.blackbox import frame_at, history, pack_signals, page, path_for, summary
from sim_records.joint_recorder import JointRecorder
from sim_records.sim_recorder import Recorder, _write, isolate_startup_heap


NAMES = tuple(f"joint_{i}" for i in range(12))


def decode(report, seq, now):
    if report["applied"] != seq-1 or report["sample_ms"] != now//1000-20:
        raise ValueError("stale")
    return SimpleNamespace(**report)


def capture(log, run, step, *, halt=False, stale=False):
    q = np.arange(12, dtype=float)/10
    peer = SimpleNamespace(target=q.copy() if not halt else np.full(12, np.nan))
    report = dict(valid=True, ok=True, confirmed=step, applied=step, sample_ms=step*20 - 20*stale,
                  q=(q+.002).tolist(), dq=(-q).tolist(), tau=(q*2).tolist())
    drive = SimpleNamespace(world=SimpleNamespace(drives=peer), halt=halt, report=report, seq=step,
                            now=(step+1)*20000, fault="MOTOR_CRC" if halt else "")
    log.capture(step, 1000+step*.02, dict(run=run, phase="HELD" if halt else "NAV", attempt=1), drive)
    # Neither a reused array nor a reused host report can rewrite an earlier sample.
    peer.target.fill(42.)
    report["q"].clear()


def test_two_missions_replay_by_step_and_no_stale_feedback(tmp_path):
    path = tmp_path/"patrol.db"
    with closing(sqlite3.connect(path)) as db:
        assert summary(db, "first") is None and page(db, "first") is None
        assert not path_for(path).exists()
        with JointRecorder(path, "L3_SIM", NAMES, decode=decode) as log:
            capture(log, None, 1)
            capture(log, "first", 2)
            capture(log, "first", 3)
            capture(log, "second", 4)
            capture(log, "second", 5, stale=True)
            capture(log, "second", 6, halt=True)
            capture(log, None, 7)
        first = summary(db, "first")
        assert first["sealed"] and first["frames"] == first["confirmed_frames"] == 2
        assert first["dropped"] == 0 and (first["first_step"], first["last_step"]) == (2, 3)
        frame = first["latest"]
        assert frame["command_valid"] and frame["feedback_valid"] and frame["sim_ms"] == 60
        assert frame["axes"][7] == dict(joint="joint_7", target_rad=.7, position_rad=.702,
                                         velocity_rad_s=-.7, torque_nm=1.4)
        first_page = page(db, "first", limit=1)
        assert first_page["next_after"] == 2 and first_page["frames"][0]["step"] == 2
        assert page(db, "first", 2) == dict(run_id="first", frames=[frame], next_after=None)
        assert page(db, "first", 3)["frames"] == []
        assert summary(db, "other") is None
        second = summary(db, "second")
        assert second["frames"] == 3 and second["confirmed_frames"] == 1
        _, stale, stop = page(db, "second")["frames"]
        assert stale["command_valid"] and not stale["feedback_valid"]
        assert stop["fault"] == "MOTOR_CRC" and not stop["command_valid"] and not stop["feedback_valid"]
        for axis in stop["axes"]:
            assert all(value is None for key, value in axis.items() if key != "joint")
        assert all(axis["position_rad"] is None for axis in stale["axes"])
        json.dumps(second, allow_nan=False)
        for after, limit in ((-1, 1), (0, True), (2**63, 2), (1, 101), (0, 0)):
            with pytest.raises(ValueError, match="INVALID_BLACKBOX_PAGE"):
                page(db, "second", after, limit)


def test_binary_layout_keeps_each_vector_in_slot_order():
    feedback = SimpleNamespace(q=range(12, 24), dq=range(24, 36), tau=range(36, 48))
    assert pack_signals(range(12), feedback) == struct.pack("<48d", *range(48))
    # A short q and long dq still add up to 48 doubles, but shift every velocity.
    feedback.q, feedback.dq = range(11), range(13)
    with pytest.raises(ValueError, match="vector length"):
        pack_signals(range(12), feedback)


def test_offline_history_pins_counters_and_rows_while_report_can_read_new_state(tmp_path):
    path = tmp_path/"patrol.db"
    with JointRecorder(path, "L3_SIM", NAMES, decode=decode) as log:
        capture(log, "run", 1)
        capture(log, "run", 2)
    with closing(sqlite3.connect(path)) as db, closing(sqlite3.connect(path_for(path))) as edit:
        with history(db, "run") as (meta, frames):
            with edit:
                edit.execute("UPDATE missions SET dropped=1")
                edit.execute("UPDATE frames SET phase='HELD' WHERE step=2")
            assert meta["dropped"] == 0 and [row["phase"] for row in frames] == ["NAV", "NAV"]
            assert summary(db, "run")["dropped"] == 1 and frame_at(db, "run", 2)["phase"] == "HELD"
        with edit:
            edit.execute("UPDATE missions SET joints=?", (json.dumps([None, *NAMES[1:]]),))
        assert summary(db, "run") is None and frame_at(db, "run", 2) is None
        with pytest.raises(ValueError, match="invalid axis names"), history(db, "run"):
            pytest.fail("replay accepted an invalid axis")


def test_slow_disk_never_blocks_control_and_loss_is_reported(tmp_path):
    path = tmp_path/"patrol.db"
    entered, release = Event(), Event()

    class SlowRecorder(JointRecorder):
        def _append(self, *args):
            entered.set()
            assert release.wait(2.)
            super()._append(*args)

    with pytest.raises(RuntimeError, match="dropped=1"):
        with SlowRecorder(path, "R7", NAMES, decode=decode, capacity=1) as log:
            capture(log, "run", 1)
            assert entered.wait(1.)
            capture(log, "run", 2)
            capture(log, "run", 3)
            release.set()
    with closing(sqlite3.connect(path)) as db:
        evidence = summary(db, "run")
        assert evidence["frames"] == 2 and evidence["dropped"] == 1


def test_missing_or_damaged_optional_sidecar_never_invents_evidence(tmp_path):
    path = tmp_path/"patrol.db"
    with closing(sqlite3.connect(":memory:")) as transient:
        assert summary(transient, "run") is None
    with closing(sqlite3.connect(path)) as db:
        path_for(path).write_bytes(b"not a recording")
        assert summary(db, "run") is None and page(db, "run") is None
        with pytest.raises(FileExistsError):
            with JointRecorder(path, "L3_SIM", NAMES, decode=decode):
                pytest.fail("would overwrite evidence from a previous boot")
        assert path_for(path).read_bytes() == b"not a recording"


def test_isolated_report_worker_distinguishes_an_exact_step_from_a_gap(tmp_path):
    from hn_patrol.report_worker import ReportSource
    from hn_patrol.store import Store

    path = tmp_path/"patrol.db"
    with closing(Store(path)) as store:
        store.write("INSERT INTO runs(id, provenance) VALUES(?,?)", "mission", "{}")
        with JointRecorder(path, "L3_SIM", NAMES, decode=decode) as log:
            capture(log, "mission", 41)
            capture(log, "mission", 43)
        report = json.loads(ReportSource.capture(store, "mission").render())
        assert report["blackbox"]["latest"]["step"] == 43
        assert json.loads(ReportSource.capture(store, "mission/joints/42").render())["frame"] is None
        exact = json.loads(ReportSource.capture(store, "mission/joints/41").render())["frame"]
        assert exact["run_id"] == "mission" and exact["step"] == 41 and len(exact["axes"]) == 12
        with pytest.raises(ValueError, match="NO_RUN"):
            ReportSource.capture(store, "other/joints/41").render()


def test_plausible_axis_values_without_if12_wire_confirmation_are_not_feedback(tmp_path, monkeypatch):
    from pathlib import Path
    root = Path(__file__).resolve().parents[3]
    monkeypatch.syspath_prepend(str(root/"firmware/hn_control/sim"))
    monkeypatch.syspath_prepend(str(root/"runtime"))
    from if12_feedback import decode_feedback
    path = tmp_path/"patrol.db"
    with JointRecorder(path, "R7", NAMES, decode=decode_feedback) as log:
        capture(log, "unverified", 41)
    with closing(sqlite3.connect(path)) as db:
        frame = summary(db, "unverified")["latest"]
    assert frame["command_valid"] and not frame["feedback_valid"]
    assert all(axis["position_rad"] is None for axis in frame["axes"])


@pytest.mark.parametrize("preexisting", [0, 80])
def test_long_patrol_restores_only_its_own_startup_heap(monkeypatch, preexisting):
    from contextlib import ExitStack
    from types import SimpleNamespace

    calls = []
    monkeypatch.setattr("sim_records.sim_recorder.gc", SimpleNamespace(
        get_freeze_count=lambda: preexisting, collect=lambda: calls.append("collect"),
        freeze=lambda: calls.append("freeze"), unfreeze=lambda: calls.append("restore")))
    with pytest.raises(InterruptedError), ExitStack() as stack:
        isolate_startup_heap(stack)
        assert calls == ([] if preexisting else ["collect", "freeze"])
        raise InterruptedError
    assert calls == ([] if preexisting else ["collect", "freeze", "restore"])


def _stalled(release, path, rows, ready):
    get = rows.get

    def wait_for_writer():
        if not release.wait(timeout=5):
            raise TimeoutError("producer waited for the stalled consumer")
        return get()

    rows.get = wait_for_writer
    _write(path, rows, ready)


def test_real_writer_can_stall_for_a_burst_and_then_drain_in_order(tmp_path, monkeypatch):
    release = mp.get_context("spawn").Event()
    monkeypatch.setattr("sim_records.sim_recorder._write", partial(_stalled, release))
    path = tmp_path/"ticks.jsonl"
    # More bytes than the OS pipe can buffer. Never read until every sample
    # has been handed off by the producer, including the final STOP.
    rows = [dict(step=i, payload="x"*8192, moving=i < 50) for i in range(1, 51)]
    with Recorder(path, capacity=len(rows)) as log:
        try:
            for row in rows:
                log.submit(row)
            assert log.submitted == 50 and log.rejected == 0 and log.partial.stat().st_size == 0
        finally:
            release.set()
    assert [json.loads(line) for line in path.read_text().splitlines()] == rows


@pytest.mark.parametrize("capacity", [0, -1, True, 1.5, None])
def test_requires_bounded_queue(tmp_path, capacity):
    with pytest.raises(ValueError):
        Recorder(tmp_path/"ticks.jsonl", capacity=capacity)


def test_detached_rows_and_publish_only_after_drain(tmp_path, monkeypatch):
    path = tmp_path/"ticks.jsonl"
    with Recorder(path) as log:
        # Pause transfer at the producer boundary. A fast queue feeder must
        # not hide a reference to a mutable object from a previous tick.
        pending = []
        with monkeypatch.context() as patch:
            patch.setattr(log.queue, "put_nowait", pending.append)
            row = dict(step=1, nav=dict(goal="도서관", xy=[1., 2.]))
            log.submit(row)
            row["step"] = 25
            row["nav"]["xy"][0] = 3.
            log.submit(row)
            row["nav"].clear()
        for item in pending:
            log.queue.put_nowait(item)
        assert log.submitted == 2 and log.rejected == 0
        assert log.partial.exists() and not path.exists()
    assert log.closed and not log.partial.exists()
    assert [json.loads(line) for line in path.read_text().splitlines()] == [
        dict(step=1, nav=dict(goal="도서관", xy=[1., 2.])),
        dict(step=25, nav=dict(goal="도서관", xy=[3., 2.])),
    ]
    log.close()
    with pytest.raises(RuntimeError, match="closed"):
        log.submit(dict(step=26))


def test_progress_is_detached_and_interrupted_trial_stays_partial(tmp_path, monkeypatch):
    path = tmp_path/"ticks.jsonl"
    with pytest.raises(InterruptedError, match="trial stopped"):
        with Recorder(path) as log:
            messages = []
            with monkeypatch.context() as patch:
                patch.setattr(log.queue, "put_nowait", messages.append)
                progress = ["NAV", {"idx": 1}]
                log.submit(dict(step=1, xy=[], truth=[], soc=.5, nav={}), progress=progress)
                progress[1]["idx"] = 2
            assert messages[0][2] == ["NAV", {"idx": 1}]
            log.queue.put_nowait(messages[0])
            raise InterruptedError("trial stopped")
    assert log.closed and not path.exists()
    assert json.loads(log.partial.read_text())["step"] == 1


def test_none_cannot_forge_end_of_stream(tmp_path):
    path = tmp_path/"ticks.jsonl"
    with pytest.raises(TypeError, match="SIM row") as error:
        with Recorder(path) as log:
            log.submit(dict(step=1))
            log.submit(None)
    assert any("rejected=1" in note for note in error.value.__notes__)
    assert log.closed and not path.exists() and log.partial.exists()


@pytest.mark.parametrize("invalid", [
    dict(step=2), dict(step=1), dict(step=True), dict(step=3, xy=[float("nan"), 0.]),
])
def test_writer_rejects_bad_evidence_even_after_valid_rows(tmp_path, invalid):
    path = tmp_path/"ticks.jsonl"
    with pytest.raises(RuntimeError, match="incomplete"):
        with Recorder(path) as log:
            log.submit(dict(step=2))
            log.submit(invalid)
    assert log.closed and not path.exists()


@pytest.mark.parametrize("race", [False, True])
def test_existing_file_is_never_replaced(tmp_path, race):
    path = tmp_path/"ticks.jsonl"
    if not race:
        path.write_text("prior")
    with pytest.raises(FileExistsError):
        with Recorder(path) as log:
            log.submit(dict(step=1))
            path.write_text("prior")
    assert path.read_text() == "prior"


def test_full_queue_latches_without_blocking_or_retrying_during_stop(tmp_path, monkeypatch):
    path = tmp_path/"ticks.jsonl"
    with pytest.raises(RuntimeError, match="rejected=3"):
        with Recorder(path, capacity=1) as log:
            attempts = []

            def full(item, block=True, timeout=None):
                assert block is False and timeout is None
                attempts.append(item)
                raise Full

            with monkeypatch.context() as patch:
                patch.setattr(log.queue, "put", full)
                for step in (1, 2, 3):
                    log.submit(dict(step=step))
            assert len(attempts) == 1 and log.submitted == 0 and log.rejected == 3
    assert log.closed and not path.exists()


def test_dead_writer_cannot_publish_a_partial_run_or_stall_shutdown(tmp_path):
    path = tmp_path/"ticks.jsonl"
    with Recorder(path, capacity=1) as log:
        log.writer.kill()
        log.writer.join(timeout=5)
        assert not log.writer.is_alive()
        # No reader can free a queue slot. The stop path can still submit
        # ticks and use a zero drain deadline without waiting for the writer.
        log.submit(dict(step=1))
        log.submit(dict(step=2))
        with pytest.raises(RuntimeError, match="timeout|incomplete"):
            log.close(timeout=0)
    assert log.closed and not path.exists()
