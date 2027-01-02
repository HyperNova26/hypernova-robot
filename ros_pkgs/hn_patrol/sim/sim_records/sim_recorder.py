# SPDX-License-Identifier: Apache-2.0
"""Lossless JSONL evidence for a single SIM producer. No ROS or device handles."""
from copy import deepcopy
import gc
import json
import multiprocessing as mp
from queue import Full
import time


def isolate_startup_heap(stack):
    """Keep the long-lived ROS/physics graph out of per-session cyclic scans.

    The campus SIM owns its process. Leave collection on for allocations made
    during patrol, including web requests, and restore before graph teardown.
    Never unfreeze a heap owned by an embedding caller.
    """
    if not gc.get_freeze_count():
        gc.collect()
        gc.freeze()
        stack.callback(gc.unfreeze)


def _write(path, rows, ready):
    # A fresh interpreter owns JSON encoding, the file and progress output.
    count = last = 0
    with path.open("x", encoding="utf8", buffering=1) as stream:
        ready.send(True)
        while True:
            index, row, progress = rows.get()
            if index != count:
                raise ValueError("SIM recorder sequence gap")
            if row is None:
                break
            if type(row["step"]) is not int or row["step"] <= last:
                raise ValueError("SIM recorder step order")
            last = row["step"]
            stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False)+"\n")
            if progress:
                print(last, progress, row["xy"], row["truth"], row["soc"], row["nav"], flush=True)
            count += 1
    ready.send(count)
    ready.close()


class Recorder:
    """Never wait for a writer in submit(). Join only after the SIM stop path."""
    def __init__(self, path, *, capacity=128):
        if type(capacity) is not int or capacity <= 0:
            raise ValueError("expected a bounded SIM queue")
        self.path, self.capacity = path, capacity
        self.submitted = self.rejected = 0
        self.closed = False

    def __enter__(self):
        if self.path.exists():
            raise FileExistsError(self.path)
        # Do not fork the DDS executor or inherit a live database connection.
        ctx = mp.get_context("spawn")
        self.queue = ctx.Queue(self.capacity)
        self.receipt, ready = ctx.Pipe(duplex=False)
        self.partial = self.path.with_name(self.path.name+".partial")
        self.writer = ctx.Process(target=_write, args=(self.partial, self.queue, ready), daemon=True)
        try:
            with ready:
                self.writer.start()
                ready.close()
                if not self.receipt.poll(15) or self.receipt.recv() is not True:
                    raise RuntimeError("SIM recorder startup timeout")
        except BaseException:
            self._release()
            raise
        return self

    def submit(self, row, *, progress=None):
        if self.closed:
            raise RuntimeError("SIM recorder closed")
        if not isinstance(row, dict):
            self.rejected += 1
            raise TypeError("expected a SIM row")
        # multiprocessing.Queue transfers asynchronously. No live state, list
        # aliases or mutable command references may escape this tick.
        if not self.rejected:
            try:
                self.queue.put_nowait(deepcopy((self.submitted, row, progress)))
                self.submitted += 1
                return
            except Full:
                pass
        # Latch the evidence failure. Keep executing STOP and feedback ticks
        # even when the consumer has failed, and never publish a partial run.
        self.rejected += 1

    def _release(self):
        self.closed = True
        if self.writer.is_alive():
            self.writer.kill()
            self.writer.join(timeout=2)
        self.queue.cancel_join_thread()
        self.queue.close()
        self.receipt.close()
        self.writer.close()

    def close(self, timeout=5., *, publish=True):
        if self.closed:
            return
        try:
            end = time.monotonic() + timeout
            try:
                self.queue.put((self.submitted, None, None), timeout=timeout)
            except Full as exc:
                raise RuntimeError("SIM recorder drain timeout") from exc
            self.writer.join(timeout=max(0., end-time.monotonic()))
            try:
                written = self.receipt.recv() if self.receipt.poll() else None
            except EOFError:
                written = None
            if self.writer.exitcode != 0 or self.rejected or written != self.submitted:
                raise RuntimeError(f"SIM recording incomplete: exit={self.writer.exitcode}, rejected={self.rejected}")
            # Only publish the final name after the worker verified the last
            # index and closed the file successfully. Never overwrite evidence.
            if publish:
                self.path.hardlink_to(self.partial)
                self.partial.unlink()
        finally:
            self._release()

    def __exit__(self, exc_type, exc, tb):
        try:
            self.close(publish=exc is None)
        except Exception as failure:
            if exc is None:
                raise
            exc.add_note(str(failure))
