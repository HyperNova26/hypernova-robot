# SPDX-License-Identifier: Apache-2.0
"""Bounded SIM-only flight recorder. No writes to the guard, clocks or grants."""
from collections import Counter, deque
import gc
import time

from hn_patrol.control import CONTROL_MS, MIN_MOTION_MS, STATE_VALID_MS

PERIOD_NS = CONTROL_MS * 1_000_000


def budget(now, stamps, deadlines, safe):
    """Explain the original admission, before a possible switch to posture hold."""
    remaining = {k: v - (now + 999_999)//1_000_000 for k, v in deadlines.items() if v is not None}
    short = [k for k, v in remaining.items() if v < MIN_MOTION_MS]
    for key, stamp in zip(("robot", "assessment", "decision"), stamps, strict=True):
        if type(stamp) is not int or stamp <= 0 or not 0 <= now - stamp*1_000_000 < (STATE_VALID_MS - CONTROL_MS)*1_000_000:
            short.append(key + "_window")
    if safe is False:
        short.append("unsafe_observation")
    return dict(deadlines_ms=deadlines, remaining_ms=remaining, blockers=short)


def spans(row):
    """Durations include waits. A spin poll is not proof of callback delivery."""
    m = row["marks"]
    times = {k: v[0] for k, v in m.items()}
    times.update(window=row["window_ns"], commit=row.get("commit_ns"))
    paced = "release_ns" in row
    for key, start, end in (
            ("period", "begin", "next"), ("pre_sample", "begin", "sample"),
            ("handoff", "begin", "handoff"), ("graph_check", "handoff" if paced else "begin", "graph_done"),
            ("velocity_read", "sample", "velocity_done"),
            ("to_window", "velocity_done", "window"), ("sample", "sample", "window"), ("to_actor", "window", "actor"),
            ("actor", "actor", "actor_done"), ("to_commit", "window", "commit"),
            ("after_commit", "commit", "sensors"), ("sensors", "sensors", "publish"),
            ("publish", "publish", "patrol"), ("patrol", "patrol", "control_done" if paced else "spin"),
            ("control_work", "begin", "control_done"),
            ("work_before_spin", "begin", "spin"), ("spin_and_top_up", "spin", "serviced"),
            ("spin", "spin", "spun"), ("top_up", "spun", "serviced"),
            ("post_control_and_wait" if paced else "after_service", "serviced", "next"),
            ("camera_and_gateway", "serviced", "operator_done"),
            ("record", "record", "record_done")):
        if times.get(start) is not None and times.get(end) is not None:
            yield key, (times[end]-times[start])/1e6


def interval_parts(before, after):
    """Additive split of one window-to-window interval, in monotonic ns.

    spin_once uses the *remaining* tick budget. Only the portion beyond it
    extends the period. A long read on the previous tick may also shorten
    this interval, hence the signed differences in work before admission.
    """
    a, b = before["marks"], after["marks"]
    if "release_ns" in before:
        # Account for the actual control entry after each absolute release.
        # Wake jitter, inbox handoff and sample costs may each decrease.
        return dict(
            tick_budget=PERIOD_NS,
            skipped=after["release_ns"]-before["release_ns"]-PERIOD_NS,
            wake_delta=(b["begin"][0]-after["release_ns"]) - (a["begin"][0]-before["release_ns"]),
            handoff_delta=(b["handoff"][0]-b["begin"][0]) - (a["handoff"][0]-a["begin"][0]),
            pre_sample_delta=(b["sample"][0]-b["handoff"][0]) - (a["sample"][0]-a["handoff"][0]),
            velocity_read_delta=(b["velocity_done"][0]-b["sample"][0]) - (a["velocity_done"][0]-a["sample"][0]),
            to_window_delta=(after["window_ns"]-b["velocity_done"][0]) - (before["window_ns"]-a["velocity_done"][0]))
    end = before["deadline_ns"]
    return dict(
        tick_budget=end-a["begin"][0],
        work_overrun=max(0, a["spin"][0]-end),
        spin_overrun=a["spun"][0]-max(end, a["spin"][0]),
        top_up=a["serviced"][0]-a["spun"][0],
        after_service=b["begin"][0]-a["serviced"][0],
        pre_sample_delta=(b["sample"][0]-b["begin"][0]) - (a["sample"][0]-a["begin"][0]),
        velocity_read_delta=(b["velocity_done"][0]-b["sample"][0]) - (a["velocity_done"][0]-a["sample"][0]),
        to_window_delta=(after["window_ns"]-b["velocity_done"][0]) - (before["window_ns"]-a["velocity_done"][0]))


def clocks(row):
    """Wall minus thread CPU includes waits and preemption, not just DDS latency."""
    m = row["marks"]
    result = {}
    paced = "release_ns" in row
    for phase, start, end in (("velocity_read", "sample", "velocity_done"), ("handoff", "begin", "handoff"),
                              ("work", "begin", "control_done" if paced else "spin"),
                              ("spin", "spin", "spun"), ("top_up", "spun", "serviced"),
                              ("post_control_and_wait" if paced else "after_service", "serviced", "next")):
        if start in m and end in m:
            wall, cpu = (m[end][i]-m[start][i] for i in (0, 1))
            result[phase] = dict(wall_ms=wall/1e6, cpu_ms=cpu/1e6, off_cpu_ms=max(0, wall-cpu)/1e6)
    return result


class Timing:
    """Keep recent samples, the first veto and the worst moving period in memory."""
    def __init__(self):
        self.recent = deque(maxlen=64)
        self.row = self.first_veto = self.slowest = self.worst_interval = None
        self.counts, self.max_ms = Counter(), {}
        self.cadence = self.input_stop = self.input_history = None
        self.intervals = Counter(count=0, over_period=0, at_least_two_periods=0, velocity_retried=0,
                                 consumed_retried=0, aged_retried=0, pair_retried=0, retry_budget_reached=0,
                                 work_overrun=0)
        self.largest_late_component = Counter()
        # Bounded 0.1 ms bins. Keep multi-period outliers in their own
        # overflow bin and retain the exact maximum separately.
        self.histogram = [0] * (2 * CONTROL_MS * 10 + 1)
        self.tail_causes = Counter()
        self.tail_retried = 0
        self.gc_start = None
        self.recording = dict(samples=0, peak_ms=0., total_ms=0., gc_overlap_ms=0.)

    def __enter__(self):
        gc.callbacks.append(self.collection)
        return self

    def __exit__(self, *exc):
        gc.callbacks.remove(self.collection)
        self.finish()

    def collection(self, phase, info):
        # Observe pauses on any Python thread. Never trigger or disable GC.
        if phase == "start":
            self.gc_start = time.monotonic_ns()
        elif self.gc_start is not None and self.row is not None:
            end = time.monotonic_ns()
            self.row.setdefault("collections", []).append((self.gc_start, end, info["generation"]))
            self.gc_start = None

    def mark(self, name):
        if self.row is not None:
            self.row["marks"][name] = (time.monotonic_ns(), time.thread_time_ns())

    def begin(self, step, *, deadline_s=None, release_ns=None):
        start = time.monotonic_ns(), time.thread_time_ns()
        if self.row is not None:
            self.row["marks"]["next"] = start
            self.finish()
        self.row = dict(step=step, marks=dict(begin=start))
        if release_ns is not None:
            self.row.update(release_ns=release_ns, deadline_ns=release_ns+PERIOD_NS)
        elif deadline_s is not None:
            self.row["deadline_ns"] = round(deadline_s*1e9)

    def spun(self, last_timeout):
        self.mark("spun")
        self.row["last_spin_timeout_ms"] = None if last_timeout is None else last_timeout*1000

    def interval(self, previous, row):
        ns = row["window_ns"] - previous["window_ns"]
        peak = self.worst_interval is None or ns/1e6 > self.worst_interval["ms"]
        if peak:
            self.worst_interval = dict(ms=ns/1e6, before=previous, after=row,
                                       from_commit_ms=(row["window_ns"] - previous["commit_ns"])/1e6)
        if "deadline_ns" not in previous:
            return
        parts = interval_parts(previous, row)
        read = row["velocity_read"]
        counters = self.intervals
        counters["count"] += 1
        self.histogram[min(ns//100_000, len(self.histogram)-1)] += 1
        if "release_ns" in previous:
            counters["skipped_slots"] += parts["skipped"] // PERIOD_NS
            if previous["marks"]["control_done"][0] > previous["deadline_ns"]:
                counters["work_overrun"] += 1
        else:
            if parts["work_overrun"]:
                counters["work_overrun"] += 1
            counters["top_up_polled"] += int(bool(previous["service"]["polls"]))
            counters["top_up_budget_hit"] += int(previous["service"]["budget_hit"])
        if read["retries"]:
            counters["velocity_retried"] += 1
            # One read loop can wait both for a newer sequence and for
            # the two messages of a matching pair. These flags can overlap.
            if read["retries"] > read["pair_retries"]:
                counters["consumed_retried" if read["first_seq"] == read["consumed"] else "aged_retried"] += 1
            if read["pair_retries"]:
                counters["pair_retried"] += 1
            if read["elapsed_ms"] >= read["until_ms"]-read["first_ms"]:
                counters["retry_budget_reached"] += 1
        if ns >= 2*CONTROL_MS*1_000_000:
            counters["at_least_two_periods"] += 1
        if peak:
            self.worst_interval["breakdown"] = dict(parts_ms={k: v/1e6 for k, v in parts.items()},
                                                    before=clocks(previous), after=clocks(row))
        if ns > CONTROL_MS*1_000_000:
            counters["over_period"] += 1
            del parts["tick_budget"]
            main = max(parts, key=parts.get)
            self.largest_late_component[main] += 1
            # Report a descriptive tail independently of admission deadlines.
            if ns >= CONTROL_MS*1_500_000:
                self.tail_causes[main] += 1
                self.tail_retried += int(bool(read["retries"]))

    def distribution(self):
        count, total = self.intervals["count"], 0
        lower = {}
        for index, amount in enumerate(self.histogram):
            total += amount
            for p in (50, 95, 99):
                if count and total*100 >= count*p:
                    lower.setdefault(f"p{p}", index/10)
        return dict(bin_ms=.1, overflow_ms=2*CONTROL_MS, lower_ms=lower,
                    tail_min_ms=1.5*CONTROL_MS, tail_count=sum(self.tail_causes.values()),
                    tail_retried=self.tail_retried, tail_largest_component=self.tail_causes)

    def admission(self, world, now, stamps, operator, manual, limit, ttl, safe):
        d = world.driver
        m = d.motion
        deadlines = dict(receiver=world.last_lease[2], patrol=m.expires_ms, operator=operator, manual=manual)
        self.row.update(patrol=dict(run_id=m.run_id, generation=m.generation, mode=m.mode, seq=m.seq,
                                    issued_ms=m.issued_ms, received_ns=d.decision_received_ns),
                        receiver=world.nav.sampled_decision, receiver_ns=world.nav.sampled_decision_ns,
                        source_ms=stamps, sample_ms=world.last_lease[0], limit_ms=limit, motion_ttl_ms=ttl,
                        safe=safe, **budget(now, stamps, deadlines, safe))

    def serviced(self, world):
        self.mark("serviced")
        d, rig = world.driver, world.sensors
        evidence = rig.decision["policy"]
        failure = getattr(getattr(world, "inbox", None), "failure", None)
        gap = getattr(rig, "input_fault", "")
        if (failure or gap) and self.input_stop is None:
            self.input_stop = dict(step=self.row["step"], reason="SIM_RECEIVER_FAULT" if failure else gap,
                                   failure=failure, receiver=world.nav.sampled_decision,
                                   grant_seq=evidence.get("grant_seq"), applied=world.drive.command)
        self.row.update(window_ns=rig.decision["window_ns"], commit_ns=evidence.get("commit_ns"),
                        grant_seq=evidence.get("grant_seq"), final_seq=evidence.get("final_seq"),
                        refusal=evidence.get("refusal"), veto_receipt=evidence.get("veto"), applied=world.drive.command,
                        service=world.service, serviced_seq=d.motion.seq, serviced_ns=d.decision_received_ns,
                        phase=d.patrol.state["phase"], reason=d.patrol.state["reason"])

    def finish(self):
        row = self.row
        self.row = None
        if not row or "window_ns" not in row:
            return
        if self.recent and self.recent[-1]["commit_ns"] is not None:
            self.interval(self.recent[-1], row)
        self.recent.append(row)
        if self.input_stop and self.input_stop["step"] == row["step"]:
            # The terminal hold and video retrieval can last much longer than
            # the rolling history. Preserve the original gap, not just rest.
            self.input_history = list(self.recent)
        self.counts["ticks"] += 1
        if "release_ns" in row:
            service = row["service"]
            if self.cadence is None:
                self.cadence = dict(skipped_slots=0, max_late_ms=0., delivered=0, failed_ticks=0)
            if len(self.recent) > 1:
                elapsed = row["release_ns"]-self.recent[-2]["release_ns"]
                self.cadence["skipped_slots"] += elapsed//PERIOD_NS - 1
            self.cadence["max_late_ms"] = max(self.cadence["max_late_ms"], service["late_ns"]/1e6)
            self.cadence["delivered"] += service["delivered"]
            self.cadence["failed_ticks"] += int(service["failed"])
        if "record_done" in row["marks"]:
            start, end = (row["marks"][name][0] for name in ("record", "record_done"))
            elapsed = (end-start)/1e6
            stats = self.recording
            stats["samples"] += 1
            stats["total_ms"] += elapsed
            stats["peak_ms"] = max(stats["peak_ms"], elapsed)
            for a, b, _ in row.get("collections", ()):
                stats["gc_overlap_ms"] += max(0, min(b, end) - max(a, start))/1e6
        if "patrol" not in row:
            return
        self.counts["motion_requests"] += 1
        if row["grant_seq"] is not None:
            self.counts["commits"] += 1
        if row["receiver"]["seq"] > row["patrol"]["seq"]:
            self.counts["receiver_ahead"] += 1
        for start, end, _ in row.get("collections", ()):
            self.max_ms["gc"] = max(self.max_ms.get("gc", 0), (end-start)/1e6)
        if (row["blockers"] or row["refusal"]) and self.first_veto is None:
            self.first_veto = list(self.recent)
        for name, value in spans(row):
            if name == "period" and value > self.max_ms.get(name, -1):
                self.slowest = row
            self.max_ms[name] = max(value, self.max_ms.get(name, -1))
        end = "control_done" if "release_ns" in row else "spin"
        if row["marks"][end][0] - row["marks"]["begin"][0] >= PERIOD_NS:
            self.counts["work_exceeded_period"] += 1
        if "release_ns" not in row and not row["service"]["prior"]:
            self.counts["top_up_only"] += 1

    def report(self):
        self.finish()
        return dict(simulation_only=True, period_ms=CONTROL_MS, minimum_ms=MIN_MOTION_MS,
                    mark_clocks_ns=["monotonic", "thread_cpu"], counts=self.counts, motion_max_ms=self.max_ms,
                    recording=self.recording, cadence=self.cadence, input_stop=self.input_stop,
                    intervals=dict(self.intervals, largest_late_component=self.largest_late_component,
                                   distribution=self.distribution()),
                    slowest_motion=self.slowest, worst_interval=self.worst_interval,
                    input_history=self.input_history,
                    veto=bool(self.first_veto), history=self.first_veto or list(self.recent))


class ObserverGap:
    """One bounded loss of positive AUTO updates on the patrol subscription alone."""
    def __init__(self):
        self.owner = None
        self.skipped = []
        self.armed_step = None
        self.start_ns = 0

    def arm(self, world):
        d, cmd = world.driver, world.drive.command
        m = d.motion
        if (self.armed_step is None and world.timing.counts["commits"] >= 50 and cmd[0] > .2
                and not d.canceling and m.active and m.mode == m.AUTO and m.generation == d.gen
                and "grant_seq" in world.drive.evidence):
            self.armed_step = world.steps
            self.owner = d.run, d.gen
            self.start_ns = time.monotonic_ns()
            self.until_ns = self.start_ns + 80_000_000

    def observer(self, base):
        gap = self

        class Delayed(base):
            def _decision(self, msg, received_ns=None):
                at = time.monotonic_ns() if received_ns is None else received_ns
                # A callback queued before arming must be delivered normally
                # even if the inbox is drained during the loss window.
                if gap.owner is not None and at >= gap.start_ns:
                    v = msg.twist
                    if (at < gap.until_ns and not self.canceling and msg.active
                            and msg.mode == msg.AUTO and msg.seq > self.motion.seq
                            and (msg.run_id, msg.generation) == gap.owner and self.gen == msg.generation
                            and v.linear.x > 0 and v.linear.y == 0):
                        gap.skipped.append(dict(seq=msg.seq, issued_ms=msg.issued_ms, at_ns=at))
                        return
                    # Never hide a withdrawal, zero, changed owner or mode.
                    gap.owner = None
                if received_ns is None:
                    super()._decision(msg)
                else:
                    super()._decision(msg, received_ns=received_ns)

        return Delayed

    def assessed(self, stamp):
        pass  # World freshness hook. The normal M1 check is unchanged.


def reproduced(report, result):
    """This verdict only covers the injected cause and the stop, never route completion."""
    if not report["veto"] or not report["skipped"] or len(report["history"]) < 2:
        return False
    prior, row = report["history"][-2:]
    r, p = row["receiver"], row["patrol"]
    derived = budget(row["window_ns"], row["source_ms"], row["deadlines_ms"], row["safe"])
    return bool(report["counts"]["commits"] >= 50 and prior["grant_seq"] and any(prior["applied"])
                and prior["step"] + 1 == row["step"] > report["armed_step"]
                and row["phase"] == "HELD" and row["limit_ms"] == row["deadlines_ms"]["patrol"]
                and all(row[k] == v for k, v in derived.items())
                and (r["run_id"], r["generation"], r["mode"]) == (p["run_id"], p["generation"], 1)
                and r["seq"] > p["seq"] and not r["retired"] and r["velocity"] == r["twist"] and any(r["velocity"])
                and r["issued_ms"] <= r["received_ms"] <= row["sample_ms"]
                and any(p["seq"] < m["seq"] <= r["seq"] and m["at_ns"] < row["window_ns"]
                        for m in report["skipped"])
                and row["blockers"] == ["patrol"] and 0 < row["remaining_ms"]["patrol"] < MIN_MOTION_MS
                and row["motion_ttl_ms"] == 0 and row["grant_seq"] is row["commit_ns"] is None
                and not any(row["applied"]) and row["reason"] == "MOTION_LEASE_EXPIRED"
                and result["held_steps"] >= 75 and not result["post_hold_motion"]
                and result.get("resume_denied") == "SIM_RESTART_REQUIRED"
                and result["stop_confirmed"] and not result["passed"])
