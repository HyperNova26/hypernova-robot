#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Run a continuous authenticated MOCK queue through two local WSS processes, with real disconnections."""
import argparse
import asyncio
from collections import Counter
import json
from pathlib import Path
import sys
import time
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "runtime/cloud/sim"))
from wss_fixture import CloudFixture
if __package__:
    from .soak_monitor import timing
else:
    from soak_monitor import timing


class WSS(CloudFixture):
    async def rpc(self, op, body=None, *, status=200):
        self.seq += 1
        arg = json.dumps(dict(type="rpc", id=self.seq, op=op, token=self.token, body=body))
        start = time.monotonic_ns()
        await self.ws.send_str(arg)
        raw = await self.ws.receive_str(timeout=3)
        self.latencies.append(time.monotonic_ns()-start)
        self.sizes["requests"] += len(arg.encode())
        self.sizes["responses"] += len(raw.encode())
        self.calls[op] += 1
        response = json.loads(raw)
        self.assertEqual((response["type"], response["id"]), ("reply", self.seq))
        if status is None:
            return response
        self.assertEqual(response.get("status", 200), status, response.get("error"))
        return response["result" if status == 200 else "error"]

    async def command(self, state, action, **params):
        if action != "enqueue":
            params["run_id"] = state["run_id"]
        params["expected_queue_version"] = state["queue_version"]
        reply = await self.rpc("command", dict(action=action, request_id=f"soak-command-{self.calls['command']}",
                                               ticket=state["session"]["ticket"], params=params), status=None)
        if action == "enqueue" and reply.get("status") == 400 and reply.get("error") == "QUEUE_VERSION":
            # A queued job may have started between the snapshot and enqueue. Never retry a
            # movement command or count a rejected append. Re-evaluate depth on the next poll.
            fresh = await self.rpc("state")
            self.assertGreater(fresh["queue_version"], state["queue_version"])
            self.conflicts += 1
            return fresh
        self.assertEqual(reply.get("status", 200), 200, reply.get("error"))
        if action == "enqueue":
            self.enqueued.append(reply["result"]["item_id"])
        return await self.rpc("state")

    async def recover(self, before):
        await self.ws.close()
        await self.connect()
        held = await self.rpc("state")
        self.assertIsNone(held["session"]["owner"])
        self.assertEqual(held["queue_state"], "HELD")
        self.assertFalse(any(held["robot"]["command"]))
        self.assertIsNone(held["goal"])
        self.assertEqual(held["store_id"], before["store_id"])
        self.assertEqual(held["run_id"], before["run_id"])
        self.assertEqual([item["id"] for item in held["queue"]], [item["id"] for item in before["queue"]])
        await self.rpc("heartbeat", dict(ticket=before["session"]["ticket"], seq=self.seq+1), status=403)
        state = await self.claim()
        await self.rpc("heartbeat", dict(ticket=before["session"]["ticket"], seq=self.seq+1), status=400)
        async with asyncio.timeout(3):
            stopped_at = None
            while True:
                self.assertEqual(state["queue_state"], "HELD")
                self.assertEqual(state["attempt"], held["attempt"])
                if state["robot"]["stopped"]:
                    # MOCK updates the plant after Patrol.tick. Observe another tick so
                    # the supervisor has actually consumed the same stationary reading.
                    if stopped_at is not None and state["now"] > stopped_at:
                        break
                    stopped_at = state["now"]
                else:
                    stopped_at = None
                await self.rpc("heartbeat", dict(ticket=state["session"]["ticket"], seq=self.seq+1))
                await asyncio.sleep(.1)
                state = await self.rpc("state")
        newer = await self.command(state, "resume")
        self.assertEqual(newer["attempt"], state["attempt"]+1)
        self.assertEqual(newer["run_id"], state["run_id"])
        return newer

    async def runTest(self):
        self.sizes, self.calls = Counter(), Counter()
        self.conflicts = 0
        self.latencies, self.enqueued = [], []
        start = time.monotonic()
        state = await self.claim()
        state = await self.command(state, "enqueue", route_id=1)
        state = await self.command(state, "arm")
        windows = []
        reconnects = 0
        next_drop = self.duration/4
        checkpoint = 30

        def record():
            window = dict(elapsed_s=time.monotonic()-start, calls=self.calls.copy(), payload_bytes=self.sizes.copy(),
                          completed=sum(r["status"] == "SUCCEEDED" for r in state["runs"]),
                          latency=timing(self.latencies), reconnects=reconnects)
            print(json.dumps(window, allow_nan=False), flush=True)
            windows.append(window)
            self.latencies.clear()

        while True:
            elapsed = time.monotonic()-start
            self.assertLess(elapsed, self.duration+120, "undrained queue")
            self.assertEqual(state["queue_state"], "ARMED")
            self.assertTrue(state["session"]["mine"])
            if elapsed >= self.duration and not state["queue"]:
                break
            if elapsed >= next_drop and reconnects < 3 and state["goal"] and state["robot"]["speed"] > 0:
                state = await self.recover(state)
                reconnects += 1
                next_drop += self.duration/4
            await self.rpc("heartbeat", dict(ticket=state["session"]["ticket"], seq=self.seq+1))
            if elapsed < self.duration and len(state["queue"]) < 2:
                state = await self.command(state, "enqueue", route_id=1)
            if elapsed >= checkpoint:
                checkpoint += 30
                record()
            await asyncio.sleep(.2)
            state = await self.rpc("state")
        self.assertEqual(reconnects, 3)
        self.assertTrue(state["runs"] and all(r["status"] == "SUCCEEDED" for r in state["runs"]))
        self.assertEqual([r["item_id"] for r in reversed(state["runs"])], self.enqueued)
        self.assertEqual(len(set(self.enqueued)), len(self.enqueued))
        self.assertEqual(self.calls["command"], len(self.enqueued)+1+reconnects+self.conflicts)
        self.assertTrue(state["robot"]["stopped"])
        self.assertFalse(any(state["robot"]["command"]))
        await self.rpc("release", {})
        record()
        self.assertEqual(sum(w["latency"]["count"] for w in windows), sum(self.calls.values()))
        self.report = dict(simulation_only=True, hardware_approved=False, policy_approved=False, restart_allowed=False,
                           checks_passed=True, hostname="127.0.0.1", model="MOCK", target_s=self.duration,
                           elapsed_s=time.monotonic()-start, completed=len(state["runs"]), reconnects=reconnects,
                           enqueued=self.enqueued, queue_version_conflicts=self.conflicts,
                           calls=self.calls, payload_bytes=self.sizes, windows=windows)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--seconds", type=int, default=600)
    cli.add_argument("--out", required=True, type=Path)
    args = cli.parse_args()
    if args.out.exists() or not 30 <= args.seconds <= 900:
        cli.error("provide a new output file and 30…900 seconds (bounded MOCK queue)")
    case = WSS()
    case.duration = args.seconds
    result = unittest.TextTestRunner(verbosity=2).run(case)
    if not result.wasSuccessful():
        sys.exit(1)
    with args.out.open("x") as output:
        json.dump(case.report, output, allow_nan=False, indent=2)
        output.write("\n")
