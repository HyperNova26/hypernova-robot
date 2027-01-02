# SPDX-License-Identifier: Apache-2.0
"""One-shot faults at the SIM receiver boundary and an independent stop verdict."""
import time

from hn_patrol.control import MIN_MOTION_MS, STATE_VALID_MS, motion_budget, state_window


class FinalVetoProbe:
    def __init__(self, kind):
        if kind not in ("deadline", "revoked"):
            raise ValueError("unknown SIM veto")
        self.trace = dict(kind=kind)

    def arm(self, world):
        d, nav = world.driver, world.nav
        if ("armed_step" in self.trace or world.timing.counts["commits"] < 50 or d.canceling
                or world.drive.command[0] <= .2 or "grant_seq" not in world.drive.evidence):
            return
        self.trace.update(armed_step=world.steps, run_id=d.run, generation=d.gen)
        commit = nav.commit_motion

        def inject(sample, send):
            # Only intercept the next proposal. Forward the real receiver's
            # callback, timestamps, sequence and limits without substitution.
            nav.commit_motion = commit
            row = world.sensors.decision
            owner = self.trace["run_id"], self.trace["generation"], 1
            if (world.steps == self.trace["armed_step"] + 1 and not d.canceling
                    and (sample["run_id"], sample["generation"], sample["mode"]) == owner
                    and sample["velocity"][0] > 0):
                start = time.monotonic_ns()
                self.trace.update(step=world.steps, start_ns=start, seq=sample["seq"])
                if self.trace["kind"] == "deadline":
                    # Delay before taking the revocation lock. Cross the first
                    # sub-23 ms instant, leaving the original grant unexpired.
                    limit = min(row["limit_ms"], world.drive.session.control.observation_deadline)
                    target = (limit - MIN_MOTION_MS)*1_000_000 + 1
                    if start < target and state_window(row["source_ms"], target):
                        time.sleep((target-start)/1e9)
                        self.trace["target_ns"] = target
                else:
                    with nav._lock:
                        nav.lease.revoke()
                self.trace["end_ns"] = time.monotonic_ns()
            return commit(sample, send)

        nav.commit_motion = inject


def verified_veto(report, result):
    """A successful injected stop is never patrol completion or a rearm."""
    fault = report["final_veto_probe"]
    if (not report["veto"] or len(report["history"]) < 2 or "end_ns" not in fault
            or report["counts"]["commits"] < 50 or result["passed"]):
        return False
    prev, row = report["history"][-2:]
    receipt = row.get("veto_receipt")
    clock, receiver = row["deadlines_ms"], row["receiver"]
    limit, ttl = motion_budget(row["window_ns"], row["source_ms"], lease_ms=clock["receiver"],
                               operator_ms=clock["operator"], motion_ms=clock["patrol"], manual_ms=clock["manual"])
    if not (receipt and prev["grant_seq"] and any(prev["applied"]) and prev["step"] == fault["armed_step"]
            and row["step"] == fault["step"] == prev["step"] + 1
            and (receiver["run_id"], receiver["generation"], receiver["seq"], receiver["mode"]) ==
            (fault["run_id"], fault["generation"], fault["seq"], 1)
            and row["window_ns"] <= fault["start_ns"] <= fault["end_ns"]
            and not row["blockers"] and row["safe"] is True and row["limit_ms"] == limit
            and ttl == row["motion_ttl_ms"] >= MIN_MOTION_MS
            and row["grant_seq"] is row["commit_ns"] is row["final_seq"] is None and not any(row["applied"])
            and row["phase"] == "HELD" and row["reason"] == result["fault"] == "POLICY_REFUSED"
            and row["refusal"] == receipt["reason"]):
        return False
    attempt = receipt["attempt"]
    if fault["kind"] == "deadline":
        if not attempt or row["refusal"] != "SHORT_LEASE" or "target_ns" not in fault:
            return False
        ns = attempt["ns"]
        original = min(limit, receiver["expires_ms"], receipt["observation_deadline_ms"])
        final = min(original, attempt["expires_ms"], min(row["source_ms"]) + STATE_VALID_MS)
        if not (state_window(row["source_ms"], ns) and attempt["seq"] >= receiver["seq"]
                and fault["start_ns"] < fault["target_ns"] == (original-MIN_MOTION_MS)*1_000_000+1
                and fault["target_ns"] <= fault["end_ns"] <= ns
                and 0 < final - (ns+999_999)//1_000_000 < MIN_MOTION_MS):
            return False
    elif fault["kind"] != "revoked" or row["refusal"] != "REVOKED" or attempt is not None:
        return False
    for key in ("held_veto", "veto_shutdown"):
        stop = result.get(key)
        if not (stop and stop["reason"] == row["refusal"] and stop["restart_allowed"] is False
                and all(stop[k] is True for k in ("confirmed", "local_stop", "released", "receiver_retired", "guard_locked"))):
            return False
    halt, last = result["halt"], result["last"]
    body, drive = last["stop"], last["physics"]
    return bool(not result["stop_confirmed"] and not result["fault_hold"] and not result["post_hold_motion"]
                and result["resume_denied"] == "SIM_RESTART_REQUIRED" and result["held_steps"] >= 249
                and last["step"] == row["step"] + result["held_steps"] and last["command"] == [0., 0., 0.]
                and last["run_id"] == result["held_run"] and result["held_generation"] == fault["generation"]
                and last["phase"] == "HELD" and last["queue"] == "HELD" and not last["stopped"]
                and drive["terminal"] and not drive["stopped"] and drive["fault"] == row["reason"]
                and body["state"] == "SUPPORTED" and body["restart_allowed"] is False and not body["passive_model"]
                and body["source"] == "SIM_OBSERVER" and body["accepted"] == body["confirmed"] == halt["confirmed"]
                and halt["ok"] and not halt["inhibited"] and not halt["catch_requested"]
                and halt["brake_sent"] == halt["brake_answered"] == halt["brake_failed"] == 0
                and halt["stop"] == 14 and halt["local_active"] and halt["completed"] >= 250
                and halt["fresh_axes"] == 0xfff and not halt["fault_axes"] and halt["motion_state"] == 2
                and halt["accepted"] == halt["confirmed"] == drive["seq"]-1 == row["step"]-1
                and not halt["restart_allowed"] and not halt["support_confirmed"])
