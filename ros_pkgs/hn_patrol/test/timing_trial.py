# SPDX-License-Identifier: Apache-2.0
"""M14. Observe the same leased receiver and patrol transitions on one SIM host."""
import numpy as np

from lease_trial import EXPIRED, verify_lease
from robustness_trial import require


ACTIONS = ("arm", "resume", "return")
DWELL = 25


class Timing:
    def __init__(self):
        self.evidence = dict(probe_step=None, rejected={})

    def record(self, sample, world, started, entered):
        sample.update(world.lease_trial.sample(), tick_ns=started, entered_ns=entered,
                      done_ns=world.step_done_ns, source_ms=world.source_ms, spins=world.spins,
                      authority_active=world.driver.motion.active)

    def wait(self, k, client, world):
        """Probe operator commands only after a measured stop and terminal cancel."""
        state = world.driver.patrol.state
        if state["reason"] != EXPIRED:
            return True  # Keep unrelated failures for the verifier.
        if self.evidence["probe_step"] is None:
            nav = world.nav
            if not nav.sampled_count:
                return False
            latest = nav.decisions[nav.sampled_count-1]
            if (latest["received_ns"] < nav.delivery.started + 10**9
                    or world.last_lease[0] - latest["issued_ms"] >= 80):
                return False
            self.evidence["probe_step"] = k
            for action in ACTIONS:
                try:
                    client.command(action, run_id=state["run_id"], expected_queue_version=state["queue_version"])
                except ValueError as exc:
                    require(str(exc) == EXPIRED, "unexpected reactivation denial")
                    self.evidence["rejected"][action] = str(exc)
                else:
                    raise AssertionError(f"{action} accepted after expiry")
        return k - self.evidence["probe_step"] >= DWELL


def timing_metrics(result, a):
    """Preserve measured timing even when an unrelated route check failed."""
    n = result["step_count"]
    start, enter, done = (a[key] / 1e6 for key in ("tick_ns", "entered_ns", "done_ns"))
    now = a["lease_ms"][:, 0]
    require(all(t.shape == (n,) and np.isfinite(t).all() for t in (start, enter, done))
            and (start <= enter).all() and (enter <= now).all() and (now < done).all()
            and (done[:-1] <= start[1:]).all(), "inconsistent M14 control clock")
    require(a["source_ms"].shape == (n, 3) and (a["source_ms"] > 0).all()
            and a["authority_active"].shape == (n,) and a["authority_active"].dtype.kind == "b"
            and a["spins"].shape == (n,) and (a["spins"] >= 1).all(), "missing ROS service times")
    age = done[:, None] - a["source_ms"]
    require((age >= 0).all(), "source from the future")
    moving = a["policy_input"].any(axis=1)
    periods = np.diff(now)
    beats = enter[::15] - start[::15]
    return dict(period_p99_ms=float(np.percentile(periods, 99)), period_max_ms=float(periods.max()),
                periods_over_24_ms=int((periods > 24).sum()), work_max_ms=float((done-enter).max()),
                work_over_20_ms=int((done-enter > 20).sum()), heartbeat_max_ms=float(beats.max()),
                heartbeat_median_ms=float(np.median(beats)), moving_max_age_ms=age[moving].max(axis=0).tolist())


def verify_timing(result, a, report):
    """Recompute timestamps using the receiver's monotonic clock, not /clock."""
    check = verify_lease(result, a, report)
    check.update(timing_metrics(result, a))
    n = result["step_count"]
    now, done = a["lease_ms"][:, 0], a["done_ns"] / 1e6
    proof = result["timing"]
    if check.get("observer_gap"):
        require(proof == dict(probe_step=None, rejected={}), "unexpected lease recovery probe")
        return check
    h = check["held_step"]
    if h is not None:
        stop, probe = check["stop_step"], proof["probe_step"]
        require(type(probe) is int and stop <= probe <= n-1-DWELL
                and proof["rejected"] == dict.fromkeys(ACTIONS, EXPIRED)
                and not a["authority_active"][probe:].any(), "missing continued hold after recovery")
        e = result["robustness"]
        count = int(a["delivered"][probe])
        require(0 < count <= len(e["decisions"])
                and e["decisions"][count-1]["received_ns"] >= e["start_ns"] + 10**9
                and 0 <= now[probe] - e["decisions"][count-1]["issued_ms"] < 80,
                "reactivation probe predates recovery")
        zero = h if "expiry_to_use_ms" in check else int(np.searchsorted(now, check["deadline_ms"]))
        check.update(expiry_to_tick_done_ms=float(done[h] - check["deadline_ms"]),
                     stop_after_zero_s=(stop-zero)/50, zero_after_hold_ticks=zero-h)
    else:
        require(proof == dict(probe_step=None, rejected={}), "unexpected recovery probe")
    return check
