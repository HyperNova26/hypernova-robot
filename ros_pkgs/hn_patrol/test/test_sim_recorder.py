# SPDX-License-Identifier: Apache-2.0
"""SIM evidence must be complete, in order, and independent of writer progress."""
from functools import partial
import json
import multiprocessing as mp
from queue import Full

import pytest

from sim_recorder import Recorder, _write, isolate_startup_heap


@pytest.mark.parametrize("preexisting", [0, 80])
def test_long_patrol_restores_only_its_own_startup_heap(monkeypatch, preexisting):
    from contextlib import ExitStack
    from types import SimpleNamespace

    calls = []
    monkeypatch.setattr("sim_recorder.gc", SimpleNamespace(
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
    monkeypatch.setattr("sim_recorder._write", partial(_stalled, release))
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
