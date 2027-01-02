# SPDX-License-Identifier: Apache-2.0
"""Require independent restart trials without upgrading any R7 patrol verdict."""
from hn_sim.acceptance.evaluate import MAP, sim_only
from hn_sim.acceptance.safety import require
from hn_sim.replay.records import equal, read


def verify_crashes(data):
    phases = dict(driving="NAV", stopping="STOPPING", position="HELD", handoff="HELD")
    require(set(data["cases"]) == set(phases) and data["restart_allowed"] is data["drive_enabled"] is False
            and equal([data[k] for k in ("crashes", "restarts", "stale_goals_accepted", "restored_goals")],
                      [4, 8, 0, 0]), "missing or unsafe queue restarts")
    for key, phase in phases.items():
        case = data["cases"][key]
        require(case["phase"] == phase and case["exit_code"] == 75 and case["rolled_back"] is True
                and case["wal_bytes"] > case["uncommitted_bytes"] > 0, "missing abrupt WAL interruption")
        require(equal(case["restarts"], [
            dict(boot=n, phase="STOPPING" if key == "stopping" and n == 2 else "HELD",
                 queue="HELD", integrity="ok", old_goal_rejected=True, restored_goals=0,
                 receipt_reapplied=False) for n in (2, 3)]), "stale patrol intent")
    return dict(source="crash.json", phases=phases, restarts=data["restarts"], restored_goals=0)


def verify_device(data):
    require(data["restart_allowed"] is False and equal(
        [data["restart_count"], data["stale_accepted"], data["unapproved_tx"]], [4, 0, 0]),
        "unsafe host or MCU restart")
    expected = []
    for peer in ("host", "mcu"):
        host = peer == "host"
        for phase, rounds in (("walk", 4), ("hold", 14)):
            expected.append(dict(
                restarted=peer, phase=phase, confirmed_rounds=rounds, approved_motor_commands=12*rounds,
                host_refusals=["POSTURE_DENIED", "IF-12 session, mode or sequence"] if host
                else ["DEVICE_SESSION", "INHIBITED"], firmware_refusals=["expired"] if host
                else ["disarmed", "session"], final_stop=3, stale_accepted=0, unapproved_tx=0,
                restart_allowed=False))
    require(equal(data["scenarios"], expected), "missing session rejection or unsafe command")
    return dict(source="device.json", restarts=len(expected), stale_accepted=0, unapproved_tx=0,
                commands_before_restart=sum(row["approved_motor_commands"] for row in data["scenarios"]))


def verify_charge(data):
    require(data["automatic_resume"] is False and len(data["cases"]) == 2, "automatic resume or missing handoff")
    runs = []
    for i, case in enumerate(data["cases"]):
        require(case["kind"] == ("PRE", "MID")[i] and len(case["run_ids"]) == 2
                and all(isinstance(v, str) and v for v in case["run_ids"])
                and all(type(case[k]) in (int, float) for k in ("before", "required", "measured"))
                and 0 < case["before"] < case["required"] <= case["measured"] <= 1
                and case["required"] >= .1 and case["stages"] == [
                    "RECONCILED", "ROBOT_IDLE", "QUEUE_CONFIRMED", "RESUME_PENDING"]
                and equal([case[k] for k in ("visits", "completed", "next_index", "outage_samples",
                                              "missed_schedules", "approval_attempt")], [[0, 1, 2], 2, i, 0, 1, 2]),
                "manual handoff or queue continuity")
        runs.extend(case["run_ids"])
    require(len(set(runs)) == 4, "duplicate attended run")
    return dict(source="charge.json", run_ids=runs, kinds=["PRE", "MID"], automatic_resume=False)


def verify_campus(data):
    require(data["map_version"] == MAP and data["terrain"] is True and data["station"] == [-48.46, 119.61]
            and len(data["cases"]) == 2, "campus v3 layers or station")
    runs = []
    for mid, case in enumerate(data["cases"]):
        require(case["kind"] == ("PRE", "MID")[mid] and case["resume"] == ("W1", "W2")[mid]
                and case["web_bypass"] is False and case["distance_m"] > 0
                and .1 <= case["at_station"] < case["required"] <= case["measured"] == .8
                and .1 <= case["final_soc"] < case["measured"]
                and equal(case["visits"], [["W1", 1 if mid else 2], ["W2", 2], ["HOME", 2]]),
                "campus approval, reserve or visit order")
        runs.append(case["run_id"])
    require(all(isinstance(r, str) and r for r in runs) and len(set(runs)) == 2, "campus run IDs")
    return dict(source="campus.json", run_ids=runs, map_version=MAP, cases=data["cases"])


def verify(root):
    evidence = {}
    for name, check in (("device", verify_device), ("charge", verify_charge), ("crash", verify_crashes),
                        ("campus", verify_campus)):
        data = read(root/f"{name}.json")
        sim_only(data)
        require(data["checks_passed"] is True, "restart trial failed")
        evidence[name] = check(data)
    log = (root/"wss.log").read_text()
    required = ("relay_restart_with_live_robot", "robot_restart_with_live_relay",
                "web_grant_is_distinct_and_revocable", "clip_uses_observed_rgb_and_survives_link_loss",
                "full_archive_preserves_pending_clip_and_duplicate_is_idempotent",
                "encoder_failure_cannot_publish_or_change_control", "clip_spooled_across_outage_and_reboot")
    require(log.rstrip().endswith("\nOK") and all("test_" + name + " (" in log for name in required),
            "missing WSS restart, authority or recording tests")
    evidence["wss"] = dict(source="wss.log", mode="localhost MOCK + SIM fixture", restarts=2)
    return evidence
