# SPDX-License-Identifier: Apache-2.0
"""M12 local SIM. Lose the costmap while the M11 crossing is still hazardous."""
import numpy as np

from campus_challenges import Crossing, physical_stop, reject_resume
from hn_patrol.campus_guard import MAX_AGE_MS


STALE = "NAV2_COSTMAP_STALE"
BLOCKED = "MOVING_OBSTACLE"
ACTIONS = ("arm", "resume", "return")
DWELL = 25  # Observe another half second after the last operator request.


class Compound(Crossing):
    """Use the same scan, veto and cancellation path as Crossing, without rearming."""

    def __init__(self):
        super().__init__()
        self.stale = self.probed = self.done = None
        self.denied = {}

    def step(self, k, world, obs, sample):
        super().step(k, world, obs, sample)
        m, d = world.campus_monitor, world.driver
        if self.held is not None:
            assert d.patrol.state["phase"] == "HELD" and world.crossing_pending
            assert not any(sample["policy_input"]) and not any(sample["command"]), "motion during hold"
            assert sample["generation"] == world.lease_generation == self.initial_generation
        sample.update(grid_sim_ns=world.steps * 20_000_000, grid_latched=m.guard.latched,
                      grid_frozen=m.inputs.freeze.exists(), grid_accepted=m.received,
                      grid_delivered_ns=m.last_received_stamp_ns, authority_active=d.motion.active,
                      crossing_pending=world.crossing_pending,
                      local_clear=world.crossing.can_resume(world.steps / 50, obs.still))

    def wait(self, k, world, client, stopped):
        d, m, o = world.driver, world.campus_monitor, world.crossing
        s, guard = d.patrol.state, m.guard
        assert s["phase"] == s["queue_state"] == "HELD" and s["reason"] == BLOCKED
        assert world.crossing_pending and not s["goal"]
        if self.held is None:
            assert self.injected is not None and o.blocked and guard.reason == "READY"
            self.held = k
            self.rejected = reject_resume(client, BLOCKED)
            self.accepted, self.last_stamp = m.received, m.last_received_stamp_ns
            self.run, self.version = s["run_id"], s["queue_version"]
            m.inputs.freeze.touch(exist_ok=False)
            return False
        assert k - self.held <= 600, "missing overlap, stop, scan clearance or post-clear grid delivery"
        assert (s["run_id"], s["queue_version"]) == (self.run, self.version)
        assert m.received == self.accepted and d.actions == 1
        if stopped and self.stopped is None:
            self.stopped = k
        if self.stale is None:
            assert o.blocked and m.last_received_stamp_ns == self.last_stamp
            if not guard.latched:
                return False
            assert guard.reason == STALE and guard.age_ms >= MAX_AGE_MS
            self.stale = k
            m.inputs.freeze.unlink()
            return False

        # The callback must run again. A new *delivered* grid is deliberately
        # not an admitted one: a stale CampusGuard needs a fresh startup.
        assert guard.latched and guard.reason == STALE and guard.grid is None
        if not o.can_resume(world.steps / 50, stopped):
            assert self.clear is None, "lost measured stop or fresh local clearance"
            return False
        if self.clear is None:
            self.clear = k
        assert d.canceled == 1 and not world.crossing_clear(stopped)
        if self.probed is None:
            stamp = m.last_received_stamp_ns
            if stamp < round(o.cleared_s * 1e9):
                return False
            assert 0 <= world.steps * 20_000_000 - stamp < MAX_AGE_MS * 1_000_000
            self.probed, self.delivery = k, stamp
            client.beat()
            for action in ACTIONS:
                try:
                    client.command(action, run_id=self.run, expected_queue_version=self.version)
                except ValueError as exc:
                    assert str(exc) == STALE, (action, exc)
                    self.denied[action] = str(exc)
                else:
                    raise AssertionError(f"{action} accepted with a stale costmap")
        if k - self.probed < DWELL:
            return False
        self.done = k
        return True

    def finish(self, world):
        assert self.done is not None and physical_stop(world)
        extra = super().finish(world)
        extra.update(held_step=self.held, compound=dict(
            freeze_step=self.held, stale_step=self.stale, restore_step=self.stale,
            last_accepted_stamp_ns=self.last_stamp, accepted_before_freeze=self.accepted,
            post_clear_delivery_ns=self.delivery, probe_step=self.probed,
            rejected=self.denied, verified_step=self.done))
        return extra


def verify_compound(result, arrays, report):
    """Check the persisted trace independently of the live wait loop."""
    c, proof, a = result["crossing"], result["compound"], arrays
    held, stop, clear = c["held_step"], c["stopped_step"], c["clear_step"]
    stale, probe, end = (proof[key] for key in ("stale_step", "probe_step", "verified_step"))
    assert result["injection_step"] < held < stale == proof["restore_step"] < clear <= probe
    assert held == proof["freeze_step"] == result["held_step"] and held < stop <= clear
    assert end == len(a["command"]) - 1 and end - probe >= DWELL
    assert c["first_seen_s"] <= c["slowed_s"] < c["blocked_s"] < c["cleared_s"]
    assert c["max_visible"] > 0 and c["min_gap_50hz_m"] > 0 and c["resumed_step"] is None
    assert a["crossing_blocked"][held:stale+1].all() and a["cylinder_hits"][held] > 0
    assert a["local_clear"][clear:].all() and not a["crossing_blocked"][clear:].any()
    assert a["crossing_pending"][held:].all()
    assert np.any((a["scale"][:held] == .7) & (a["command"][:held, 0] > 0))
    assert np.allclose(a["policy_input"], a["authorized"] * a["scale"][:, None])
    assert not a["policy_input"][held+1:].any() and not a["command"][held+1:].any()
    assert not a["authorized"][stop:].any() and not a["authority_active"][stop:].any()
    assert a["stopped"][stop:].all() and a["joint_dwell"][stop:].all()
    for key in ("generation", "lease_generation"):
        assert c["initial_generation"] > 0 and (a[key][held:] == c["initial_generation"]).all()

    grid = result["campus"]
    assert grid["latched"] and not grid["ready"] and grid["reason"] == STALE
    assert not a["grid_latched"][:stale].any() and a["grid_latched"][stale:].all()
    assert a["grid_age_ms"][stale] >= MAX_AGE_MS
    assert a["grid_frozen"][held+1:stale+1].all() and not a["grid_frozen"][stale+1:].any()
    assert (a["grid_accepted"][held:] == proof["accepted_before_freeze"]).all()
    assert grid["received"] == proof["accepted_before_freeze"] > 0
    assert (a["grid_delivered_ns"][held:stale+1] == proof["last_accepted_stamp_ns"]).all()
    stamp = proof["post_clear_delivery_ns"]
    assert proof["last_accepted_stamp_ns"] > 0 and stamp == a["grid_delivered_ns"][probe]
    assert a["grid_sim_ns"][stale] < round(c["cleared_s"] * 1e9) <= stamp
    assert 0 <= a["grid_sim_ns"][probe] - stamp < MAX_AGE_MS * 1_000_000
    assert result["resume_rejected"] == result["last_reason"] == BLOCKED
    assert proof["rejected"] == dict.fromkeys(ACTIONS, STALE)
    assert result["measured_stop"] and result["nav_actions"] == result["canceled"] == 1
    assert result["events"] == ["acquire", "FollowPath", "revoke", "canceled"]
    assert report["run"]["attempt"] == 1 and report["run"]["status"] == "HELD" and not report["visits"]
    assert not any(e["kind"] == "REACTIVATED" for e in report["events"])
