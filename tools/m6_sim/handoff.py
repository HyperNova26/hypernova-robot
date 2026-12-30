# SPDX-License-Identifier: Apache-2.0
"""R7 attended-charge rehearsal using M5 MOCK and disposable SQLite files only.

M5 owns route validation, travel, queue insertion, restart, and resume. This
fixture models the missing human confirmation and separate reactivation gates.
It never sends commands to a device or certifies electrical or physical safety.
"""
from contextlib import closing
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from hn_patrol.engine import Observation, Patrol, join
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


# Synthetic daytime clock, independent of the machine running the test.
EPOCH = 1798678800.0  # 2026-12-31 10:00 KST
ATTENDANT = "mock-field-01"
OPERATOR = "mock-console-02"


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def until(sim, condition):
    for _ in range(800):
        sim.step(.05)
        if condition(sim.patrol.state):
            return
    raise RuntimeError(f"fixture timed out in {sim.patrol.state['phase']}")


@dataclass(frozen=True)
class Reading:
    captured_at: float
    device: Observation
    mcu_boot: int | None = None
    robot: str = "HYPER-v1"
    board: str = "R7-MOCK"
    power_checked: bool | None = True
    location_valid: bool = True
    estop: bool = False


def handoff(path, campus, mid):
    """Intercept DOCK before Simulator can issue its next automatic charger observation."""
    # Even when called directly, never reuse a pre-existing patrol database.
    path.touch(exist_ok=False)
    with closing(Patrol(path, campus, mode="MOCK", clock=lambda: EPOCH)) as p:
        sim = Simulator(p)
        sim.seed_demo()
        if not mid:
            sim.inject("low_battery")
        first = p.command("job", "enqueue", route_id=1)["item_id"]
        p.command("start", "arm")
        if mid:
            until(sim, lambda s: s["idx"] == 1 and s["phase"] == "NAV")
            sim.inject("low_battery")
        until(sim, lambda s: s["phase"] == "DOCK")
        require(p.obs.still and math.dist(p.obs.xy, campus.station) <= .2, "HANDOFF_POSITION")
        require(not sim.docked and not sim.charging and not any(sim.command), "AUTO_CHARGER_STARTED")
        s = p.state
        p.command("hold", "pause", run_id=s["run_id"])
        later = p.command("later", "enqueue", route_id=2, scheduled_at=sim.now+120)["item_id"]
        p.command("daily", "schedule", route_id=2, scheduled_at=sim.now+60, weekdays=list(range(7)))
        report = p.report(s["run_id"])
        charge = report["charges"][0]
        require(charge["kind"] == ("MID" if mid else "PRE"), "WRONG_CHARGE")
        require(s["queue_state"] == "HELD" and not s["goal"] and charge["started_at"] is None,
                "HANDOFF_NOT_HELD")
        anchor = dict(source="MOCK_DEVICE", at=sim.now, run_id=s["run_id"], item_id=first,
                      charge_id=charge["item_id"], next_id=later, attendant=ATTENDANT,
                      robot="HYPER-v1", board="R7-MOCK", mcu_boot=1, pack=p.obs.pack,
                      soc=p.obs.soc, stopped=p.obs.still, xy=p.obs.xy, required_soc=charge["required_soc"],
                      map_version=campus.version, revision=report["revision"],
                      visited=[v["name"] for v in report["visits"]])
        with p.transaction():
            p.event("MOCK_HANDOFF", **anchor)
        return anchor  # Closing the sole M5 writer models loss of logic power.


def field_record(anchor):
    """Independent mock attendant log. Nothing here is a device measurement."""
    t = anchor["at"]
    return dict(source="MOCK_FIELD_LOG", attendant=ATTENDANT, charge_id=anchor["charge_id"],
                run_id=anchor["run_id"], pack=anchor["pack"], seated=t+1, drive_isolated=t+2,
                logic_off=t+3, manual_permission=t+4, supervised=True, started=t+5, ended=t+600,
                current_a=0., current_checked=t+601, permission_revoked=t+602, detached=t+603)


def check_field(anchor, note, boot):
    require(isinstance(note, dict) and note.get("source") == "MOCK_FIELD_LOG", "FIELD_RECORD_REQUIRED")
    require(all(note.get(k) == anchor[k] for k in ("attendant", "run_id", "charge_id", "pack")),
            "FIELD_IDENTITY")
    require(note.get("supervised") is True, "SUPERVISION_REQUIRED")
    times = [anchor["at"]] + [note.get(k) for k in (
        "seated", "drive_isolated", "logic_off", "manual_permission", "started", "ended",
        "current_checked", "permission_revoked", "detached")] + [boot]
    require(all(type(t) in (int, float) and math.isfinite(t) for t in times) and
            all(a < b for a, b in zip(times, times[1:])), "FIELD_SEQUENCE")
    current = note.get("current_a")
    require(type(current) in (int, float) and current == 0., "CURRENT_NOT_ZERO")


class Recovery:
    """Test-only approvals. M5 stays HELD until the real Patrol.resume transaction."""

    def __init__(self, patrol, anchor, boot):
        self.p, self.a, self.boot = patrol, anchor, boot
        self.stage = "RESTART"
        self.mcu_boot = None
        self.events = []

    def check_device(self, sample):
        p, a, o = self.p, self.a, sample.device
        require(p.mode == "MOCK" and p.state["run_id"] == a["run_id"] and
                p.state["item"] == a["item_id"], "RUN_CHANGED")
        # A boot ID identifies a boot, not its ordering. The deterministic
        # fixture samples the MOCK device at the same tick as its decision.
        require(all(type(v) is int and 0 < v < 2**32 for v in (sample.mcu_boot, a.get("mcu_boot"))),
                "BOOT_ID_INVALID")
        require(self.mcu_boot is None or sample.mcu_boot == self.mcu_boot, "BOOT_CHANGED")
        require(sample.mcu_boot != a["mcu_boot"] and self.boot <= sample.captured_at == p.clock(),
                "STALE_READING")
        require((sample.robot, sample.board, o.pack) == (a["robot"], a["board"], a["pack"]),
                "DEVICE_CHANGED")
        require(sample.power_checked is True and sample.estop is False and sample.location_valid is True
                and not o.block and o.still and not o.obstacle and o.control == "IDLE" and
                math.dist(o.xy, p.map.station) <= .2, "DEVICE_UNCONFIRMED")
        require(o.charging is False and o.docked is False, "SEPARATION_CONFLICT")
        require(o.soc >= a["required_soc"], "CHARGE_SHORT")
        route = p._check_route()
        require(route["revision"] == a["revision"] and p.map.version == a["map_version"], "PLAN_CHANGED")
        return route

    def reconcile(self, note, sample):
        p, a = self.p, self.a
        require(self.stage == "RESTART" and p.state["charge_id"] == a["charge_id"], "CHARGE_ID")
        check_field(a, note, self.boot)
        route = self.check_device(sample)
        # The MOCK auto-charger cannot consume a human log. Import only verified
        # timestamps into this disposable store, without manufacturing samples
        # in the outage or marking the original patrol RUNNING.
        with p.transaction():
            p.event("MOCK_FIELD_IMPORT", evidence=note, imported_at=p.clock())
            cid = a["charge_id"]
            change = p.db.execute("""UPDATE charges SET docked_at=?,started_at=?,ended_at=?,
                separated_at=?,final_soc=? WHERE item_id=? AND run_id=? AND pack=? AND ended_at IS NULL""",
                (note["seated"], note["started"], note["ended"], note["detached"], sample.device.soc,
                 cid, a["run_id"], a["pack"]))
            require(change.rowcount == 1, "CHARGE_ID")
            change = p.db.execute("""UPDATE queue_items SET status='SUCCEEDED',reason=''
                WHERE id=? AND kind='CHARGE' AND parent_id=? AND status='HELD'""", (cid, a["item_id"]))
            require(change.rowcount == 1, "CHARGE_PARENT")
            prefix = join(*(s["path"] for s in route["segments"][:p.state["idx"]]))
            p.state.update(charge_id=None, access=[], return_path=[], depart_path=prefix, reason="RESUME_REQUIRED")
            p.changed()
            p.event("MOCK_RECONCILED", source="MOCK_DEVICE", pack=sample.device.pack, soc=sample.device.soc,
                    captured_at=sample.captured_at, mcu_boot=sample.mcu_boot, charge_id=cid)
        self.mcu_boot = sample.mcu_boot
        self.stage = "RECONCILED"
        self.events.append(self.stage)

    def approve(self, step, sample):
        p, a = self.p, self.a
        previous = {"ROBOT_IDLE": "RECONCILED", "QUEUE_CONFIRMED": "ROBOT_IDLE", "RESUME": "QUEUE_CONFIRMED"}
        require(self.stage == previous[step], "APPROVAL_ORDER")
        try:
            self.check_device(sample)
        except ValueError as exc:
            # A return to the previously observed ID must not revive consent.
            self.stage = "INVALIDATED"
            with p.transaction():
                p.event("MOCK_APPROVAL_REVOKED", mcu_boot=self.mcu_boot, reason=str(exc))
            raise
        require(p.state["queue_state"] == "HELD" and p.state["goal"] is None, "UNEXPECTED_ACTIVATION")
        if step == "RESUME":
            p.command("explicit-resume", "resume", run_id=a["run_id"], expected_queue_version=self.version)
        else:
            # An active HELD job cannot accept 'arm' in M5. Queue consent is a
            # separate event; only explicit resume can atomically re-arm that job.
            with p.transaction():
                p.event("MOCK_" + step, operator=OPERATOR, queue_version=p.state["queue_version"],
                        mcu_boot=self.mcu_boot)
            self.version = p.state["queue_version"]
        self.stage = step
        self.events.append(step)


# Every negative case names the expected independent rejection, not just any exception.
CASES = {
    "precharge": "", "midcharge": "", "no_record": "FIELD_RECORD_REQUIRED",
    "wrong_attendant": "FIELD_IDENTITY", "wrong_job": "FIELD_IDENTITY",
    "unattended": "SUPERVISION_REQUIRED", "no_isolation": "FIELD_SEQUENCE",
    "no_logic_off": "FIELD_SEQUENCE", "no_manual_permission": "FIELD_SEQUENCE",
    "no_end": "FIELD_SEQUENCE", "current_unknown": "CURRENT_NOT_ZERO", "current_nonzero": "CURRENT_NOT_ZERO",
    "permit_still_on": "FIELD_SEQUENCE", "not_detached": "FIELD_SEQUENCE", "out_of_order": "FIELD_SEQUENCE",
    "old_mcu": "STALE_READING", "old_bms": "STALE_READING", "changed_pack": "DEVICE_CHANGED",
    "unknown_soc": "DEVICE_UNCONFIRMED", "low_soc": "CHARGE_SHORT", "still_connected": "SEPARATION_CONFLICT",
    "lost_location": "DEVICE_UNCONFIRMED", "estop": "DEVICE_UNCONFIRMED", "moving": "DEVICE_UNCONFIRMED",
    "power_unknown": "DEVICE_UNCONFIRMED", "changed_board": "DEVICE_CHANGED",
    "no_robot_approval": "APPROVAL_ORDER", "no_queue_consent": "APPROVAL_ORDER",
    "fault_before_resume": "DEVICE_UNCONFIRMED", "queue_changed": "QUEUE_VERSION",
    "map_changed": "MAP_OR_APPROVAL", "no_resume": "AWAITING_RESUME",
    "missing_boot": "BOOT_ID_INVALID", "boot_change_idle": "BOOT_CHANGED",
    "boot_change_queue": "BOOT_CHANGED", "boot_change_resume": "BOOT_CHANGED",
    "boot_loss_resume": "BOOT_ID_INVALID",
}


def scenario(case, path):
    campus = CampusMap.synthetic()
    a = handoff(path, campus, mid=case != "precharge")
    note = field_record(a)
    # This log is physically separate from the closed MOCK database.
    field = path.with_suffix(".field.json")
    changes = {
        "wrong_attendant": dict(attendant="other"), "wrong_job": dict(charge_id=a["next_id"]),
        "unattended": dict(supervised=False), "no_isolation": dict(drive_isolated=None),
        "no_logic_off": dict(logic_off=None), "no_manual_permission": dict(manual_permission=None),
        "no_end": dict(ended=None), "current_unknown": dict(current_a=None),
        "current_nonzero": dict(current_a=.05), "permit_still_on": dict(permission_revoked=None),
        "not_detached": dict(detached=None), "out_of_order": dict(detached=note["ended"]-1),
    }
    note.update(changes.get(case, {}))
    if case != "no_record":
        with field.open("x", encoding="utf-8") as stream:
            json.dump(note, stream, allow_nan=False)
    boot = a["at"] + 620
    device = Observation(*campus.station, soc=.80, control="IDLE")
    device_changes = {"changed_pack": dict(pack="different"), "unknown_soc": dict(soc=None),
                      "moving": dict(speed=.06, stopped=False),
                      "low_soc": dict(soc=.10), "still_connected": dict(docked=True)}
    reading = Reading(boot, replace(device, **device_changes.get(case, {})), mcu_boot=2)
    sample_changes = {"old_mcu": dict(mcu_boot=1), "missing_boot": dict(mcu_boot=None),
                      "old_bms": dict(captured_at=a["at"]),
                      "power_unknown": dict(power_checked=None), "changed_board": dict(board="PCBA-MOCK"),
                      "lost_location": dict(location_valid=False), "estop": dict(estop=True)}
    reading = replace(reading, **sample_changes.get(case, {}))
    with closing(Patrol(path, campus, mode="MOCK", clock=lambda: boot)) as p:
        before = p.report(a["run_id"])
        original = next(e["detail"] for e in before["events"] if e["kind"] == "MOCK_HANDOFF")
        missed = [e for e in p.events() if e["kind"] == "MISSED"]
        require(original == a and p.state["reason"] == "RESTART" and p.obs is None and
                p.state["charge_id"] == a["charge_id"] and len(missed) == 1, "RESTORE_FAILED")
        require([v["name"] for v in before["visits"]] == a["visited"] and
                before["charges"][0]["ended_at"] is None, "UNPROVEN_CHARGE")
        require(not any(a["at"] < r["at"] < boot for r in before["samples"]), "FABRICATED_SAMPLE")
        # Probe the M5 API before the first new observation. Neither command
        # may skip reactivation or start a different job after restart.
        for action, expected in (("arm", "RESUME_REQUIRED"), ("resume", "WAIT_FOR_SAFE_STOP")):
            try:
                p.command("premature-" + action, action)
            except ValueError as exc:
                require(str(exc) == expected, "WRONG_BOOT_GUARD")
            else:
                raise RuntimeError("M5 accepted an unobserved restart")
        blocked = []

        def verify_held():
            obs = reading.device
            if reading.captured_at < boot or reading.mcu_boot == a["mcu_boot"]:
                obs = replace(obs, safe=False, soc=None, stopped=False, fault="STALE")
            require(p.tick(obs) is None and p.state["queue_state"] == "HELD"
                    and p.state["run_id"] == a["run_id"] and not p.state["goal"], "PREMATURE_GOAL")
            require(not p.one("SELECT id FROM queue_items WHERE status='RUNNING'") and
                    p.pending(boot)[0]["id"] == a["next_id"], "QUEUE_BYPASS")
            blocked.append(gate.stage)

        gate = Recovery(p, original, boot)
        verify_held()
        reason = ""
        try:
            note = json.loads(field.read_text(encoding="utf-8")) if field.exists() else None
            gate.reconcile(note, reading)
            verify_held()
            for step in ("ROBOT_IDLE", "QUEUE_CONFIRMED"):
                if (step, case) in (("ROBOT_IDLE", "no_robot_approval"), ("QUEUE_CONFIRMED", "no_queue_consent")):
                    continue
                if (step, case) in (("ROBOT_IDLE", "boot_change_idle"), ("QUEUE_CONFIRMED", "boot_change_queue")):
                    reading = replace(reading, mcu_boot=3)
                gate.approve(step, reading)
                verify_held()
            if case in ("boot_change_resume", "boot_loss_resume"):
                reading = replace(reading, mcu_boot=3 if case == "boot_change_resume" else None)
            if case == "fault_before_resume":
                reading = replace(reading, device=replace(reading.device, safe=False))
                verify_held()
            if case == "queue_changed":
                p.command("changed", "enqueue", route_id=2)
            if case == "map_changed":
                campus.version = "synthetic-replacement"
            if case == "no_resume":
                p.clock = lambda: boot + 30
                reading = replace(reading, captured_at=p.clock())
                verify_held()
                reason = "AWAITING_RESUME"
            else:
                gate.approve("RESUME", reading)
        except ValueError as exc:
            reason = str(exc)
        if reason:
            verify_held()
            goal = None
        else:
            goal = p.tick(reading.device)
            expected_goal = "W2" if a["visited"] else "W1"
            require(goal and goal["name"] == expected_goal and goal["run_id"] == a["run_id"] and
                    goal["attempt"] == 2, "WRONG_REJOIN")
        report = p.report(a["run_id"])
        charge = report["charges"][0]
        confirmed = bool(gate.events)
        require((charge["separated_at"] is not None) == confirmed and
                (charge["final_soc"] is not None) == confirmed, "CHARGE_EVIDENCE")
        return dict(passed=reason == CASES[case], mode=p.mode, source="M5_MOCK_WITH_TEST_GATES",
                    kind=charge["kind"], expected=CASES[case] or "RESUMED", observed=reason or "RESUMED",
                    run_id=a["run_id"], item_id=a["item_id"], charge_id=a["charge_id"],
                    visited=a["visited"], held_checks=blocked, approvals=gate.events, missed_recurring=len(missed),
                    later_item_id=a["next_id"], queue_state=p.state["queue_state"], charge_confirmed=confirmed,
                    offline_observation=None, offline_seconds=boot-a["at"], last_soc=a["soc"],
                    field_record=note, boot_at=boot, captured_at=reading.captured_at,
                    reconciled_mcu_boot=gate.mcu_boot, observed_mcu_boot=reading.mcu_boot,
                    post_boot_source="MOCK_DEVICE", operator=OPERATOR, handoff_at=a["at"],
                    required_soc=a["required_soc"], final_soc=charge["final_soc"],
                    next_goal=goal["name"] if goal else None, hardware_tested=False)


def run_scenarios():
    """Run each injection against an independent, newly created MOCK database."""
    results = {}
    with TemporaryDirectory(prefix="hn-m6-handoff-") as directory:
        for case in CASES:
            try:
                result = scenario(case, Path(directory) / (case + ".db"))
            except (ValueError, RuntimeError) as exc:
                result = dict(passed=False, mode="MOCK", hardware_tested=False, error=str(exc))
            results["handoff_" + case] = result
    return results
