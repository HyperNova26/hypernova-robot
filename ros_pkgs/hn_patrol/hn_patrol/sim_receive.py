# SPDX-License-Identifier: Apache-2.0
"""Bounded handoff from the SIM executor to the sole patrol state owner."""
from collections import deque
from threading import Event, Lock, Thread
import time


class Inbox:
    """Exchange one FIFO batch at a tick boundary. Never run handlers under the lock."""

    def __init__(self, capacity=128):
        if type(capacity) is not int or capacity < 1:
            raise ValueError("invalid receiver capacity")
        self.capacity = capacity
        self._pending = deque()
        self._lock = Lock()
        self._closing = Event()
        self._thread = None
        self.failure = None

    def put(self, handler, *args):
        with self._lock:
            if self.failure is not None or self._closing.is_set():
                return
            if len(self._pending) >= self.capacity:
                self.failure = "overflow"
                return
            self._pending.append((handler, args))

    def stamped(self, handler):
        def receive(msg):
            self.put(handler, msg, time.monotonic_ns())
        return receive

    def drain(self):
        with self._lock:
            batch, self._pending = self._pending, deque()
        delivered = 0
        for handler, args in batch:
            try:
                handler(*args)
            except Exception as exc:
                self.failure = self.failure or type(exc).__name__
                break
            delivered += 1
        return delivered

    def start(self, node):
        from rclpy.executors import SingleThreadedExecutor
        self._start(node, SingleThreadedExecutor(context=node.context))

    def _start(self, node, executor):
        if self._thread is not None or self._closing.is_set():
            raise RuntimeError("receiver cannot restart")
        self._executor = executor
        executor.add_node(node)

        def run():
            try:
                while not self._closing.is_set() and executor.context.ok():
                    executor.spin_once(timeout_sec=.1)
            except Exception as exc:
                self.failure = self.failure or type(exc).__name__
            finally:
                if not self._closing.is_set():
                    self.failure = self.failure or "executor exited"
                executor.remove_node(node)

        self._thread = Thread(target=run, name="hn-patrol-rx", daemon=True)
        self._thread.start()

    def close(self):
        if self._closing.is_set():
            return
        self._closing.set()
        if self._thread is not None:
            self._executor.wake()
            self._thread.join()
            self._executor.shutdown()
