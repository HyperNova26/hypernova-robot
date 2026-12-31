#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Bounded live endurance check. Measure a full patrol and then a loaded idle period."""
import argparse
import json
import os
from pathlib import Path
import time

from hn_gateway.sensor_gateway import IntegratedGateway
from m26_http_trial import Operator

SECONDS = 180
POLL_HZ = 10
MAX_GAP_MS = 100
MAX_RSS_GROWTH_MIB = 32


def resident_mib():
    # Current Linux resident set, not the lifetime peak. Covers the Python
    # process (including MuJoCo and the gateway), excludes Nav2 children.
    pages = int(Path("/proc/self/statm").read_text().split()[1])
    return pages * os.sysconf("SC_PAGE_SIZE") / 2**20


class LoadedGateway(IntegratedGateway):
    def __init__(self, patrol, world):
        super().__init__(patrol, world)
        self.start = self.last = time.monotonic()
        self.cpu = time.process_time()
        self.seq = world.drive.seq
        self.missing = 0
        self.gaps = []
        self.rss = []

    def tick(self, dt):
        super().tick(dt)
        now = time.monotonic()
        # Only count steps driven by this gateway. The final shutdown drain
        # independently steps the world after the HTTP service has stopped.
        report = self.sim.drive.report
        self.seq += 1
        self.missing += int(not report["valid"] or report["confirmed"] != self.seq)
        self.gaps.append(1000*(now-self.last))
        self.last = now
        if len(self.gaps) % 50 == 0:
            self.rss.append([now-self.start, resident_mib()])

    def finish(self, folder):
        elapsed = self.last-self.start
        initial = next(m for t, m in self.rss if t >= 30.)
        post = [m for t, m in self.rss if t >= 30.]
        missing = self.missing
        data = dict(seconds=elapsed, ticks=len(self.gaps), missing=missing, mean_hz=len(self.gaps)/elapsed,
                    max_interval_ms=max(self.gaps), p99_interval_ms=sorted(self.gaps)[int(.99*len(self.gaps))],
                    over_25ms=sum(g > 25 for g in self.gaps), cpu_seconds=time.process_time()-self.cpu,
                    rss_mib=self.rss, max_growth_mib=max(post)-initial, initial_mib=initial,
                    limits=dict(gap_ms=MAX_GAP_MS, growth_mib=MAX_RSS_GROWTH_MIB, load_s=SECONDS, poll_hz=POLL_HZ))
        data["passed"] = (elapsed >= SECONDS and not missing and data["mean_hz"] >= 45.
                          and max(self.gaps) < MAX_GAP_MS and max(post)-initial < MAX_RSS_GROWTH_MIB)
        (folder/"resources.json").write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")
        if not data["passed"]:
            raise RuntimeError("M26 load limits exceeded, see resources.json")
        print("PASS M26 load", len(self.gaps), "ticks", missing, "missing", flush=True)


def load(operator):
    operator.run("patrol")
    operator.result["passed"] = False
    operator.token = ""
    start = time.monotonic()
    last = n = 0
    worst = 0.
    while time.monotonic()-start < SECONDS:
        sent = time.monotonic()
        state = operator.state(renew=False)
        worst = max(worst, time.monotonic()-sent)
        nav, p = state["nav2"], state["nav2"]["physics"]
        assert not state["session"]["owner"] and not state["run_id"] and not nav["active"]
        assert not any(state["robot"]["command"]) and nav["motion_stopped"] and p["terminal"]
        assert p["seq"] > last and p["feedback_axes"] == 12 and p["stopped"] and not p["fault"]
        last = p["seq"]
        n += 1
        time.sleep(max(0., start + n/POLL_HZ - time.monotonic()))
    operator.result.update(polls=n, max_http_ms=worst*1000, load_s=time.monotonic()-start)
    assert n >= SECONDS*POLL_HZ-1 and worst < .15
    operator.result["passed"] = True


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if not __debug__:
        parser.error("enable assertions")
    op = Operator(args.url)
    try:
        load(op)
    finally:
        args.output.write_text(json.dumps(op.result, ensure_ascii=False, allow_nan=False)+"\n")
