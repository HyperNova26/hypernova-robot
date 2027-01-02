# SPDX-License-Identifier: Apache-2.0
"""Recreate the SIM controller on recorded sensor windows, never on saved targets."""
import numpy as np

from hn_patrol.control import STATE_VALID_MS, state_window
from hn_policy.session import HEALTH_MS
from sim_records.sensor_replay import check


class PolicyReplay:
    def __init__(self, run_id, *, m36=False, policy_name="CampusTrot"):
        self.policy_name = policy_name
        self.m36 = m36
        check(type(run_id) is int and 0 < run_id < 2**31, "missing guard run")
        self.run_id = run_id
        self.installations = []
        self.times = []
        self.min_ttl = 40
        self.last_seq = self.last_ns = self.last_grant = self.last_generation = 0

    def cycle(self, drive, row, before):
        policy, cmd = row["policy"], row["applied"]
        receiver = policy["receiver"]
        start = row["window_ns"]
        check(type(start) is int and start > self.last_ns and "refusal" not in policy, "invalid policy window")
        self.last_ns = start
        if row["intent"]:
            check(receiver["run_id"] == policy["run_id"] == self.run_id and
                  receiver["generation"] == row["generation"] >= self.last_generation and
                  receiver["seq"] >= self.last_seq and
                  row["lease"][1:] == [receiver["issued_ms"], receiver["expires_ms"]], "changed decision")
            self.last_seq, self.last_generation = receiver["seq"], receiver["generation"]
        else:
            check(receiver is policy["run_id"] is None and not any(cmd), "pre-start permission")
        if "installed_ns" in policy:
            check(not any(cmd) and drive.still and policy["stop_samples"] >= 401 and
                  policy["installed_ns"] >= start, "replacement without standstill")
            self.installations.append(dict(step=row["step"], actor=policy["actor"], mode=policy["mode"],
                                           generation=policy["generation"], moving_steps=0))
            self.last_ns = policy["installed_ns"]
        if any(cmd):
            binding = self.installations[-1]
            mode = 2 if row["manual"] else 1
            check(binding["step"] < row["step"] and
                  binding["generation"] == row["generation"] == policy["generation"] and
                  binding["mode"] == receiver["mode"] == policy["mode"] == mode and
                  binding["actor"] == policy["actor"] == (self.policy_name if self.m36 else "OmniTrot" if mode == 2 else "SteeringTrot") and
                  self.last_grant < receiver["seq"] == policy["grant_seq"] <= policy["final_seq"] and
                  policy["if12_seq"] == drive.seq + 1, "wrong policy owner")
            binding["moving_steps"] += 1
            end = policy["commit_ns"]
            check(type(end) is int and end >= start and state_window(row["source_ms"], end), "late result")
            self.times.append((end-start)/1.e6)
            self.last_ns, self.last_grant = end, receiver["seq"]
            self.last_seq = policy["final_seq"]
            self.min_ttl = min(self.min_ttl, row["ttl_ms"])
        else:
            check("grant_seq" not in policy and row["ttl_ms"] == 40, "walking grant while stopped")

        def commit(sample, send):
            send(policy["commit_ns"], policy["final_seq"], policy["final_expires_ms"], policy["final_velocity"])

        # Fresh IF-12 feedback, physics and scan memory are regenerated in the
        # sanitized replay. Use only the recorded host clock at the two edges.
        inputs = dict(row)
        regenerated = drive.cycle(inputs, cmd, before["speed_scale"], run_id=policy["run_id"],
                                  receiver=receiver, commit=commit, finished=lambda: policy["installed_ns"])
        check(regenerated == policy and inputs["ttl_ms"] == row["ttl_ms"], "policy replay mismatch")

    def summary(self, case, moved):
        expected = {"complete": [1, 1, 1, 1], "handoff": [1, 2, 1, 1], "crc": [1]}
        if self.m36:
            expected = {"patrol": [1, 1, 2, 1, 1, 1, 1], "missing": [1], "blocked": [1, 1], "stall": [1, 1, 1], "return": [1, 1, 1]}
        check([x["mode"] for x in self.installations] == expected[case] and
              all(x["moving_steps"] > 0 for x in self.installations) and len(self.times) == moved,
              "incomplete policy sequence")
        return dict(guard_run_id=self.run_id, installations=self.installations,
                    proposals=moved, min_remaining_ms=self.min_ttl, max_window_ms=max(self.times),
                    p95_window_ms=float(np.percentile(self.times, 95)))


def budget(row):
    p = row["policy"]
    end = p["commit_ns"]
    limit = min(row["limit_ms"], p["final_expires_ms"], p["observed_ms"] + HEALTH_MS,
                min(row["source_ms"]) + STATE_VALID_MS)
    cap = 40 if p["receiver"]["velocity"] == p["final_velocity"] else 23
    return min(cap, limit - (end + 999_999) // 1_000_000)
