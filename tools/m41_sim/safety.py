# SPDX-License-Identifier: Apache-2.0
"""Read the offline R7 evidence. A reproducible unsafe stop still fails F15."""
import hashlib
import json
from pathlib import Path
import re


HANDOVERS = {"auto", "teleop", "short", "expired", "source"}
PASSIVE = {"late_catch", "partial_catch"}
POWER = {"interlock", "rail_down", "supply_lost"}
STOPS = HANDOVERS | PASSIVE | POWER | {"brake_only", "bad_report", "prior_interlock", "cut", "crc"}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def check_physical_evidence(case, audit):
    """A supported stop needs every axis reply and the independent dwell check."""
    steps, wire, observer = audit["steps"], audit["wire"], audit["observer"]
    require(type(steps) is int and wire.get("completed") == steps > 0
            and wire.get("go_active") == wire.get("go_replies") == 12 * steps
            and wire.get("crc_errors") == 0 and observer.get("state") == "SUPPORTED"
            and observer.get("samples") == 4001 and observer.get("fault_latched") is False
            and observer.get("automatic") is False, case+" physical evidence")


def report(work, name):
    if name == "stops":
        raw = (work/"stops/summary.json").read_bytes()
    else:
        raw = (work/f"{name}-native.json").read_bytes()
        require(raw == (work/f"{name}-sanitized.json").read_bytes(), name+" replay mismatch")
    data = json.loads(raw)
    require(data["simulation_only"] is True and data["hardware_approved"] is False
            and data.get("restart_allowed", False) is False and data.get("policy_approved", False) is False,
            name+" unexpected approval")
    if name in ("stops", "m38_contracts"):
        require(data["policy_approved"] is False, name+" policy approval")
    return data


def diagnosis(name, trial, state):
    d = trial["diagnosis"]
    require(d["simulation_only"] is True and d["board"] == "R7" and d["run_id"] == name
            and d["observed_us"] - trial["event_us"] == 5_000_000 and d["accepted"] == d["confirmed"] > 0
            and d["support"] == state and d["support_source"] == "SIM_OBSERVER"
            and d["passive_model"] is (name in PASSIVE) and d["hardware_support"] == "UNKNOWN"
            and d["restart_allowed"] is False, name+" incorrect stop diagnosis")
    return d


def stop_trials(work, data):
    trials = data["trials"]
    require(data["board"] == "R7" and data["robots"] == 1 and set(trials) == STOPS, "M37 coverage")
    for name, trial in trials.items():
        folder = work/"stops"/name
        hashes = trial["sha256"]
        require(set(hashes) == {"session.json", "bus.jsonl.gz", "physics.npz"}, name+" missing evidence")
        for file, digest in hashes.items():
            with (folder/file).open("rb") as stream:
                require(hashlib.file_digest(stream, "sha256").hexdigest() == digest, name+" changed "+file)
        require(trial == dict(json.loads((folder/"session.json").read_bytes()), sha256=hashes)
                and trial["case"] == name, name+" session mismatch")
        supported = name in HANDOVERS or name == "late_catch"
        expected = "SUPPORTED" if supported else "UNSAFE"
        d = diagnosis(name, trial, expected)
        f, o = trial["final"], trial["observer"]
        require(trial.get("final_veto_stop_confirmed") is (name in HANDOVERS)
                and f["support_confirmed"] is False and f["restart_allowed"] is False
                and f["accepted"] == f["confirmed"] == d["confirmed"] == trial["wire"]["completed"]
                and o["ok"] is True and o["fault_latched"] is True and o["state"] == expected
                and all(o[k] is False for k in ("early", "old", "automatic", "eligible", "repeat", "rebound"))
                and trial["metrics"]["supported_stop"] is supported and (not supported or o["samples"] == 4001),
                name+" false support or restart")
        if name in HANDOVERS:
            require(f["stop"] == 14 and f["completed"] == 250 and f["fresh_axes"] == 4095
                    and f["local_active"] is True and f["inhibited"] is False and f["fault_axes"] == 0
                    and not f["catch_requested"] and f["motion_state"] == 2
                    and d["joint_motion"] == "QUIET" and not f["brake_sent"], name+" incomplete hold")
    require(len({trials[n]["sha256"]["bus.jsonl.gz"] for n in PASSIVE | {"rail_down"}}) == 1,
            "passive model changed MCU traffic")
    return {n for n, t in trials.items() if t["observer"]["state"] == "SUPPORTED"}


def contracts(data, assets):
    wiring, switch = data["wiring"], data["replacement"]
    require(all(data[k] == assets[k] for k in ("scene_sha256", "urdf_sha256"))
            and set(wiring) == {"PCBA", "R7"} and wiring["PCBA"] == wiring["R7"]
            and wiring["R7"]["displacement_m"] > .1, "M38 wiring mismatch")
    for trial in (wiring["R7"], switch):
        audit = trial["audit"]
        require(audit["go_active"] == audit["go_replies"] == 12 * audit["completed"] > 0
                and audit["crc_errors"] == 0 and trial["joint_samples"] > audit["completed"]
                and all(re.fullmatch("[0-9a-f]{64}", trial[k]) for k in ("go_sha256", "trajectory_sha256")),
                "M38 incomplete motion")
    require(switch["board"] == "R7" and switch["boot_count"] == 1 and switch["stopped"] is True
            and switch["actors"] == ["SteeringTrot", "OmniTrot"] and switch["generations"] == [11, 14],
            "M38 replacement mismatch")
    return wiring["R7"]["audit"]["completed"], switch["audit"]["completed"]


def faults(trials):
    require(set(trials) == POWER | {"persistent_crc"}, "M38 fault coverage")
    for name, t in trials.items():
        d = diagnosis(name, t, "UNSAFE")
        require(t["motion"] == "UNSAFE" and re.fullmatch("[0-9a-f]{64}", t["traffic_sha256"]),
                name+" missing fault evidence")
        if name in POWER:
            require(t["stop"] == 2 and d["fault"] == "INTERLOCK" and d["brake_axes"] == 0,
                    name+" interlock mismatch")
        else:
            require(t["stop"] == 14 and d["brake_axes"] == 11 and d["brake_failed_axes"] == ["RR_calf"]
                    and d["local_fault_axes"] == ["RR_calf"], "M38 missing partial brake")
    return len(trials)


def reversals(trials):
    expected = {"forward_reverse": 6, "reverse_forward": 7}
    require(trials.keys() == expected.keys(), "M40 reversal coverage")
    for name, t in trials.items():
        require(t["generation"] == expected[name] and t["fault"] == "UNSUPPORTED_MOTION"
                and t["observed_us"] == 5_000_000 and t["quiet_samples"] >= 401
                and 0 <= t["max_joint_rate_rad_s"] <= .02 and t["shutdown_settled"] is True
                and t["healthy_stop"] is False and t["restart_allowed"] is False
                and re.fullmatch("[0-9a-f]{64}", t["traffic_sha256"]), name+" unsafe reversal verdict")
    return len(trials)


def summarize(work: Path) -> dict:
    stops = report(work, "stops")
    supported = stop_trials(work, stops)
    wiring, replacement = contracts(report(work, "m38_contracts"), stops["assets"])
    failed = faults(report(work, "m38_faults")["trials"])
    holds = reversals(report(work, "m40_reversal")["trials"])
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False, restart_allowed=False,
                f15="FAIL", stop_trials=len(STOPS), handover_supported=len(supported & HANDOVERS),
                passive_supported=len(supported & PASSIVE), stop_unsafe=len(STOPS - supported),
                fault_unsafe=failed, reversal_holds=holds, wiring_steps=wiring, replacement_steps=replacement)
