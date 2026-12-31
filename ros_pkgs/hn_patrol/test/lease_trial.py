# SPDX-License-Identifier: Apache-2.0
"""M14 campus SIM. Surface a receiver expiry on the first control tick that sees it.

The receiver remains the only source of velocity and of original deadlines.
This observer can withdraw an intent, never issue a grant or extend its life.
"""
import math

import numpy as np


EXPIRED = "MOTION_LEASE_EXPIRED"


class LeaseTrial:
    """One opt-in SIM session. A latched fault requires a new session."""

    def __init__(self):
        self.fault = ""
        self._watch = None
        self._last_ms = -1
        self._deadline = 0
        self._sample = None

    def check(self, command, now, issued, expires, generation, *, retired, active_generation,
              goal_id, zero_grant=False):
        """Use one atomic receiver sample and the matching live AUTO intent.

        Pass active_generation=0 when disconnected, canceled, changing goals,
        unhealthy or vetoed elsewhere. A fresh zero Motion disarms the watch.
        A zero *output* alone does not: either half of a DDS pair may arrive first.
        """
        if not math.isfinite(now) or now < self._last_ms or now < 0:
            raise ValueError("nonmonotonic SIM receiver sample")
        self._last_ms = now
        if not (issued == expires == 0 or 0 < issued <= now and issued < expires <= issued + 80):
            raise ValueError("invalid original SIM lease")
        moving = any(command)
        if moving and (not issued or now >= expires or retired or zero_grant or not generation):
            raise ValueError("receiver returned an unleased velocity")
        self._deadline = expires if moving else 0
        owner = (generation, goal_id) if generation == active_generation > 0 and goal_id else None
        if not self.fault:
            if owner != self._watch or zero_grant:
                self._watch = None
            if owner and moving:
                self._watch = owner
            elif self._watch and expires and now >= expires:
                # An intervening valid renewal may never have been sampled by
                # physics. The receiver remembers the final admitted deadline
                # across retirement and rejects all later same-generation grants.
                self.fault = EXPIRED
            elif retired:
                # Explicit withdrawal before expiry is not a timeout.
                self._watch = None
        self._sample = dict(lease_nav_generation=active_generation, lease_zero_grant=bool(zero_grant),
                            lease_watched=bool(owner and owner == self._watch), lease_latched=bool(self.fault))
        return self.fault

    def latch_at_use(self, now_ns):
        """M19: the original moving grant expired between sampling and integration."""
        if (not self.may_move or not self._deadline or type(now_ns) is not int
                or now_ns < self._deadline * 1_000_000):
            raise ValueError("no expired moving grant at use")
        self.fault = EXPIRED
        self._sample["lease_latched"] = True

    def sample(self):
        """Attach the pre-integration snapshot to this tick, even on a veto."""
        if self._sample is None:
            raise RuntimeError("missing M14 receiver sample")
        return self._sample.copy()

    @property
    def may_move(self):
        """The receiver's grant cannot outlive the corresponding live AUTO intent."""
        return bool(self._sample and self._sample["lease_watched"] and not self.fault)


def _require(value, reason):
    if not value:
        raise ValueError(reason)


def verify_lease(result, arrays, report):
    """Reconstruct the first expiry from clocks, then match the durable cancellation."""
    a, trial = arrays, result["robustness"]
    n = result["step_count"]
    lease = a["lease_ms"]
    _require(lease.shape == (n, 3) and np.isfinite(lease).all() and (np.diff(lease[:, 0]) > 0).all(),
             "invalid receiver clock")
    for key in ("lease_latched", "lease_retired", "lease_watched", "lease_zero_grant", "stopped", "joint_dwell"):
        _require(a[key].shape == (n,) and a[key].dtype.kind == "b", "invalid " + key)
    for key in ("lease_nav_generation", "lease_generation", "generation"):
        _require(a[key].shape == (n,) and a[key].dtype.kind in "iu", "invalid " + key)
    moving = a["policy_input"].any(axis=1)
    _require(moving.any() and np.array_equal(a["command"], a["policy_input"]), "missing applied motion")
    now, issued, expiry = lease[moving].T
    _require(((0 < issued) & (issued <= now) & (now < expiry) & (expiry <= issued + 80)).all()
             and not a["lease_retired"][moving].any(), "motion outside original permit")
    owners = a["lease_nav_generation"][moving]
    _require((owners > 0).all() and (owners == a["lease_generation"][moving]).all()
             and a["lease_watched"][moving].all() and not a["lease_zero_grant"][moving].any(),
             "motion without matching live AUTO intent")
    k = trial["delay_after_step"]
    _require(type(k) is int and 0 <= k < n - 1 and moving[k] and a["lease_watched"][k]
             and not a["lease_zero_grant"][k] and a["lease_nav_generation"][k] == a["lease_generation"][k] > 0,
             "missing live watch at moving injection")
    if result.get("freshness", {}).get("mode") == "gap":
        from freshness_trial import verify_gap
        return verify_gap(result, a, report)
    if trial["conditions"]["delay_ms"] != 120:
        _require(np.count_nonzero(moving[k+1:] & a["lease_watched"][k+1:]) > 20
                 and not a["lease_latched"].any() and result["held_step"] is None
                 and report["run"]["status"] == "SUCCEEDED", "unexpected interruption")
        return dict(fault="", held_step=None)

    # The last renewal may arrive AFTER sampling tick k but BEFORE injection.
    # M13 holds both streams for 120 ms, longer than any allowed grant.
    start = trial["start_ns"] / 1e6
    _, issued, deadline = lease[k+1]
    _require(lease[k, 0] <= start <= lease[k+1, 0] and 0 < issued <= start < deadline <= issued + 80
             and (lease[k+1:, 1:] == [issued, deadline]).all(), "changed original deadline")
    sampled = held = int(np.searchsorted(lease[:, 0], deadline))
    _require(k < sampled < n, "no expired receiver sample")
    extra = {}
    # The pre-physics check may be the first observer of the deadline.
    # Only a nonzero candidate with independently recorded use time qualifies.
    if ("freshness" in result and a["window_request"][sampled-1].any()
            and a["window_ns"][sampled-1]/1e6 >= deadline):
        held -= 1
        use_ms = a["window_ns"][held]/1e6
        _require(lease[held, 0] < deadline <= use_ms <= a["done_ns"][held]/1e6 < lease[sampled, 0],
                 "expiry outside pre-integration window")
        if result["freshness"]["mode"] == "edge":
            # The DDS thread may have admitted a final renewal after k.
            # From k+1 through the veto the delayed FIFO admits no new grant.
            _require(k+1 < held and a["turn_request"][k+1].any()
                     and (a["window_request"][k+1:held+1] == a["turn_request"][k+1]).all(),
                     "changed request during the original grant")
        extra.update(expiry_to_use_ms=float(use_ms-deadline), receiver_step=sampled)
    _require(k < held < n and result["held_step"] == held and result["last_reason"] == EXPIRED,
             "hold missed first expiry tick")
    generation = int(a["lease_generation"][k])
    before = slice(k, held+1)
    _require(generation > 0 and (a["lease_generation"][k:] == generation).all()
             and (a["generation"][k:] == generation).all()
             and (a["lease_nav_generation"][before] == generation).all()
             and a["lease_watched"][before].all() and not a["lease_zero_grant"][before].any(),
             "expiry outside active moving intent")
    _require(not a["lease_latched"][:held].any() and a["lease_latched"][held:].all()
             and not a["lease_retired"][k:sampled].any() and a["lease_retired"][sampled:].all()
             and not moving[held:].any(), "premature withdrawal or motion after expiry")
    stop = np.flatnonzero(a["stopped"][held:] & a["joint_dwell"][held:])
    _require(len(stop) and stop[0] >= 25 and result["measured_stop"] and not result["nav_canceling"],
             "unconfirmed sustained stop")
    stopped = int(held+stop[0])
    dwell = slice(stopped-25, None)
    _require(a["stopped"][stopped:].all() and a["joint_dwell"][stopped:].all()
             and (np.linalg.norm(a["velocity"][dwell, :2], axis=1) < .02).all()
             and (abs(a["omega"][dwell, 2]) < .05).all() and (abs(a["dq"][dwell]) <= .02).all(),
             "motion during measured stop")

    run, events = report["run"], report["events"]
    _require(run["status"] == "HELD" and run["reason"] == EXPIRED and run["attempt"] == 1
             and not report["visits"] and not any(e["kind"] == "REACTIVATED" for e in events),
             "mission did not remain held")
    nav = [e["detail"] for e in events if e["kind"] == "NAV2"]
    _require([e["event"] for e in nav] == result["events"] == ["acquire", "FollowPath", "revoke", "canceled"]
             and result["nav_actions"] == result["canceled"] == 1, "missing unique cancellation")
    goal = nav[0]["identity"][0]
    if "freshness" in result:
        goals = [e["detail"]["goal"] for e in events if e["kind"] == "GOAL"]
        _require(len(goals) == 1 and goals[0]["name"] == "W1" and goals[0]["id"] == goal
                 and goals[0]["run_id"] == run["id"] and goals[0]["attempt"] == 1,
                 "cancellation does not match the interrupted goal")
    _require(all(list(e["identity"]) == [goal, run["id"], 1] and e["generation"] == generation for e in nav)
             and [e["detail"]["reason"] for e in events if e["kind"] == "HELD"] == [EXPIRED]
             and [e["detail"] for e in events if e["kind"] == "REVOKE"] == [dict(goal_id=goal, reason=EXPIRED)],
             "wrong revoked goal or reason")
    # PatrolNav.revoke records the latest robot stamp BEFORE spinning the tick.
    _require(abs(nav[2]["sim_time_s"] - a["nav_clock"][held-1]) < 1e-8
             and nav[3]["sim_time_s"] >= nav[2]["sim_time_s"], "late or unordered cancellation")
    return dict(fault=EXPIRED, generation=generation, deadline_ms=float(deadline), held_step=held,
                expiry_to_sample_ms=float(lease[sampled, 0]-deadline), stop_step=stopped, **extra)
