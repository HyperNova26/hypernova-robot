# SPDX-License-Identifier: Apache-2.0
"""M19 observer-only fault injection and pre-integration state check."""
import time

from hn_patrol.control import CONTROL_MS, STATE_VALID_MS, state_window, stop


PROFILE = dict(observer_depth=1, receiver_depth=10, state_ms=STATE_VALID_MS, reserve_ms=CONTROL_MS)
GAP_NS = 220_000_000
WINDOW = "STATE_WINDOW_SHORT"


class Freshness:
    """No callbacks run on PatrolNav while the 50 Hz executor is integrating."""

    def __init__(self, mode):
        if mode not in ("latest", "gap", "edge"):
            raise ValueError("unexpected M19 mode")
        self.mode = mode
        self.start_ns = self.after_step = None
        self.skipped = []
        self.snapshot = None
        self.cutoff = None

    def observer(self, base):
        if self.mode != "gap":
            return base
        trial = self

        class GapObserver(base):
            # Suppress only this observer. In particular, do not interrupt
            # receipt of STOP, grants or Twist in GuardedSimNav.
            def _decision(self, msg):
                if trial.start_ns is not None:
                    now = time.monotonic_ns()
                    if now < trial.start_ns + GAP_NS:
                        trial.skipped.append((now, msg.seq, msg.issued_ms))
                        return
                super()._decision(msg)

        return GapObserver

    def before(self, driver, command, expires):
        source = driver.source_times()
        now = time.monotonic_ns()
        if self.mode == "edge" and self.after_step is not None and self.start_ns is None and any(command):
            # Deliberately preempt the SIM consumer once, inside the 120 ms
            # delivery outage. Keep the independent DDS receiver running.
            remaining = expires*1_000_000-now
            if 0 < remaining <= 35_000_000:
                self.start_ns = now
                time.sleep(remaining/1e9)
                now = time.monotonic_ns()
        self.snapshot = dict(window_ns=now, decision_received_ns=driver.decision_received_ns,
                             decision_seq=driver.motion.seq, window_request=command)
        if any(command):
            if now >= expires * 1_000_000:
                return stop(), "MOTION_LEASE_EXPIRED"
            if not state_window(source, now):
                return stop(), WINDOW
        return command, ""

    def revoked(self, reason):
        if self.mode in ("gap", "edge") and self.cutoff is None:
            self.cutoff = dict(reason=reason, revoked_ns=time.monotonic_ns())

    def assessed(self, stamp):
        if self.cutoff is not None and "patrol_ms" not in self.cutoff:
            self.cutoff["patrol_ms"] = stamp

    def record(self, k, sample, injection):
        sample.update(self.snapshot)
        if self.mode == "edge" and injection is not None:
            self.after_step = injection
        # Establish a moving, delayed grant stream before dropping observations.
        if (self.mode == "gap" and self.start_ns is None and injection is not None
                and k >= injection + 45 and sample["policy_input"][0] > .2):
            self.after_step = k
            self.start_ns = time.monotonic_ns()

    def evidence(self, world):
        return dict(profile=PROFILE, mode=self.mode, after_step=self.after_step, start_ns=self.start_ns,
                    skipped=self.skipped.copy(), observer_depth=world.driver.decision_reader.qos_profile.depth,
                    receiver_depth=world.nav.decision_reader.qos_profile.depth,
                    **(dict(cutoff=self.cutoff) if self.mode in ("gap", "edge") else {}))


def verify_window(result, a):
    """Reconstruct the pre-physics veto without using the runtime predicate."""
    import numpy as np
    from robustness_trial import require

    f, n = result["freshness"], result["step_count"]
    require(f["profile"] == PROFILE and f["observer_depth"] == 1 and f["receiver_depth"] == 10
            and f["mode"] in ("latest", "gap", "edge") and "fastdds" in result, "wrong M19 reader profile")
    now, seq, rx = (a[k] for k in ("window_ns", "decision_seq", "decision_received_ns"))
    src, lease = a["source_ms"], a["lease_ms"]
    require(all(x.shape == (n,) and x.dtype.kind == "i" and (x > 0).all() for x in (now, seq, rx))
            and src.shape == lease.shape == (n, 3) and src.dtype.kind == "i"
            and (src > 0).all() and (src <= now[:, None]//1_000_000).all(), "invalid M19 source or clock")
    changed = seq[1:] != seq[:-1]
    require((np.diff(seq) >= 0).all() and (np.diff(rx) >= 0).all()
            and np.array_equal(changed, np.diff(rx) > 0)
            and (np.diff(src[:, 2])[~changed] == 0).all()
            and (src[:, 2] <= rx//1_000_000).all() and (rx <= a["tick_ns"]).all()
            and (rx[1:][changed] >= a["done_ns"][:-1][changed]).all()
            and (rx[1:][changed] <= a["service_end_ns"][:-1][changed]).all(),
            "decision receipt outside the observer service window")
    require((lease[:, 0] <= now/1e6).all() and (now <= a["done_ns"]).all(),
            "check outside control interval")
    requests = a["window_request"]
    require(requests.shape == (n, 3) and requests.dtype.kind == "f" and np.isfinite(requests).all(),
            "invalid pre-window request")
    age = now[:, None] - src * 1_000_000
    blocked = (age >= 100_000_000).any(axis=1) | (now/1e6 >= lease[:, 2])
    denied = requests.any(axis=1) & blocked
    allowed = requests.copy()
    allowed[blocked] = 0
    require(np.array_equal(allowed, a["turn_request"]) and not a["policy_input"][blocked].any()
            and not a["command"][blocked].any(), "motion bypassed the state window")
    moving = a["policy_input"].any(axis=1)
    require(moving.any(), "missing moving observation")
    if f["mode"] != "gap":
        require(f["skipped"] == [], "undeclared observer interruption")
        if f["mode"] == "latest":
            require(f["start_ns"] is f["after_step"] is None, "undeclared preemption")
        elif result["passed"]:
            h, start, cut = result["held_step"], f["start_ns"], f["cutoff"]
            require(type(h) is int and type(start) is int and f["after_step"] == result["robustness"]["delay_after_step"]
                    and f["after_step"] < h and np.flatnonzero(denied).tolist() == [h]
                    and lease[h, 0] <= start/1e6 and 0 < lease[h, 2]*1_000_000-start <= 35_000_000
                    and cut["reason"] == result["last_reason"] == "MOTION_LEASE_EXPIRED"
                    and now[h] <= cut["revoked_ns"] <= a["done_ns"][h]
                    and cut["revoked_ns"]//1_000_000 <= cut["patrol_ms"] <= a["done_ns"][h]//1_000_000
                    and (age[h] < 100_000_000).all() and a["lease_watched"][h] and not a["lease_retired"][h],
                    "incomplete expiry-at-use injection")
        if result["passed"] and denied.any():
            h = result["held_step"]
            require(result["robustness"]["name"] == "delay120" and type(h) is int
                    and np.flatnonzero(denied).tolist() == [h] and a["lease_latched"][h]
                    and lease[h, 0] < lease[h, 2] <= now[h]/1e6, "unexpected pre-integration veto")
    # Match the two independent subscribers by sender sequence, not by
    # delivery order or by assigning a later time to an old observation.
    sent = {row["seq"]: row["issued_ms"] for row in result["robustness"]["decisions"]}
    common = [(s, stamp) for s, stamp in zip(seq, src[:, 2]) if s in sent]
    require(common and all(sent[s] == stamp for s, stamp in common), "mismatched decision sender times")
    return dict(veto_steps=np.flatnonzero(denied).tolist(), matching_ticks=len(common),
                max_moving_age_ms=(age[moving].max(axis=0)/1e6).tolist(),
                max_receipt_age_ms=float((rx/1e6-src[:, 2]).max()),
                max_seq_jump=int(np.diff(seq).max()), repeated_ticks=int((~changed).sum()))


def verify_gap(result, a, report):
    """Only a deliberate loss on the patrol observer can pass this negative control."""
    import numpy as np
    from repeat_audit import stopped
    from robustness_trial import require

    f, r = result["freshness"], result["robustness"]
    check = verify_window(result, a)
    start, k, h = f["start_ns"], f["after_step"], result["held_step"]
    require(f["mode"] == "gap" and r["name"] == "combined13" and type(start) is int
            and type(k) is int and type(h) is int and r["delay_after_step"] + 45 <= k < h < result["step_count"]
            and a["service_end_ns"][k] <= start <= a["tick_ns"][k+1]
            and a["policy_input"][k, 0] > .2 and check["veto_steps"] == [h], "missing moving observer gap")
    seq, rx = a["decision_seq"], a["decision_received_ns"]
    last = int(seq[k+1])
    skipped = np.asarray(f["skipped"])
    require(skipped.ndim == 2 and skipped.shape[1] == 3 and len(skipped) >= 2 and skipped.dtype.kind == "i"
            and (np.diff(skipped[:, :2], axis=0) > 0).all() and (np.diff(skipped[:, 2]) >= 0).all()
            and (skipped[:, 2] <= skipped[:, 0]//1_000_000).all() and skipped[0, 1] > last
            and start <= skipped[0, 0] and skipped[-1, 0] < start+GAP_NS
            and skipped[-1, 0]-skipped[0, 0] >= 120_000_000, "invalid discarded observer samples")
    sent = {row["seq"]: row["issued_ms"] for row in r["decisions"]}
    ticks = np.searchsorted(a["done_ns"], skipped[:, 0], side="right")-1
    require((ticks > k).all() and (skipped[:, 0] <= a["service_end_ns"][ticks]).all()
            and all(sent.get(s) == stamp for s, stamp in skipped[:, 1:]),
            "discarded decision not confirmed by service and sender clocks")
    restored = np.flatnonzero(seq > last)
    require(len(restored) and (j := int(restored[0])) > h and rx[j] >= start+GAP_NS
            and seq[j] > skipped[-1, 1] and (seq[k+1:j] == last).all()
            and not a["walk_ready"][k+1:j].all() and a["walk_ready"][-1]
            and not a["authority_active"][j:].any() and a["lease_retired"][j:].all()
            and not a["lease_watched"][j:].any(), "missing silence or recovery")
    age = a["window_ns"][:, None] - a["source_ms"]*1_000_000
    require((age[k+1:h, 2] < 100_000_000).all() and 100_000_000 <= age[h, 2] < 120_000_000
            and (age[h, :2] < 100_000_000).all() and age[h:j, 2].max() >= 120_000_000,
            "wrong observer cutoff")
    now, issued, deadline = a["lease_ms"][h]
    count = int(a["delivered"][h])
    require(count > 0, "no independent grant during observer gap")
    decision = r["decisions"][count-1]
    require(decision["active"] and not decision["retired"] and decision["seq"] > last
            and decision["issued_ms"] == issued and decision["expires_ms"] == deadline
            and issued <= now <= a["window_ns"][h]/1e6 < deadline <= issued+80
            and np.array_equal(np.asarray(decision["velocity"], np.float32), a["window_request"][h])
            and a["lease_watched"][h] and not a["lease_retired"][h] and not a["lease_zero_grant"][h]
            and not a["lease_latched"].any()
            and decision["generation"] == a["lease_generation"][h] == a["lease_nav_generation"][h] > 0,
            "missing live independent velocity at veto")
    require(not a["policy_input"][h:].any() and not a["command"][h:].any()
            and not a["window_request"][h+1:].any() and (a["generation"][h:] == decision["generation"]).all()
            and result["measured_stop"] and stopped(a, len(seq)-1) and not result["nav_canceling"],
            "motion or incomplete stop after observer gap")
    run = report["run"]
    nav = [e["detail"] for e in report["events"] if e["kind"] == "NAV2"]
    goals = [e["detail"]["goal"] for e in report["events"] if e["kind"] == "GOAL"]
    require(len(goals) == 1 and goals[0]["run_id"] == run["id"] and goals[0]["attempt"] == 1
            and goals[0]["name"] == "W1", "wrong interrupted goal")
    cut = f["cutoff"]
    assessed, revoked = cut["patrol_ms"], cut["revoked_ns"]
    require(cut["reason"] == WINDOW and type(assessed) is type(revoked) is int
            and a["window_ns"][h] <= revoked and revoked//1_000_000 <= assessed <= a["done_ns"][h]//1_000_000
            and (assessed-a["source_ms"][h, :2] < 120).all(), "unproven cutoff time")
    # The state fault has priority in Patrol.tick. Between the pre-physics
    # STOP and that observation the same sender stamp can reach 120 ms.
    reason = "STATE_STALE" if assessed-a["source_ms"][h, 2] >= 120 else WINDOW
    require(result["last_reason"] == run["reason"] == reason and run["status"] == "HELD"
            and run["attempt"] == 1 and not report["visits"]
            and [e["event"] for e in nav] == result["events"] == ["acquire", "FollowPath", "revoke", "canceled"]
            and abs(nav[2]["sim_time_s"] - a["nav_clock"][h-1]) < 1e-8
            and nav[3]["sim_time_s"] >= nav[2]["sim_time_s"]
            and all(e["generation"] == decision["generation"]
                    and list(e["identity"]) == [goals[0]["id"], run["id"], 1] for e in nav)
            and result["nav_actions"] == result["canceled"] == 1
            and [e["detail"]["reason"] for e in report["events"] if e["kind"] == "HELD"] == [reason]
            and [e["detail"] for e in report["events"] if e["kind"] == "REVOKE"]
            == [dict(goal_id=nav[0]["identity"][0], reason=reason)]
            and not any(e["kind"] == "REACTIVATED" for e in report["events"]), "missing timely held cancellation")
    return dict(fault=WINDOW, patrol_reason=reason, observer_gap=True, held_step=h, restored_step=j, skipped=len(skipped),
                patrol_age_ms=int(assessed-a["source_ms"][h, 2]),
                motion_age_ms=float(age[h, 2]/1e6), remaining_lease_ms=float(deadline-a["window_ns"][h]/1e6))
