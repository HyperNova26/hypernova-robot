# SPDX-License-Identifier: Apache-2.0
"""Acceptance requires both jobs, inspection evidence, charging and a healthy stop."""


def acceptance(result):
    jobs, reports = result["jobs"], result["reports"]
    if (len(reports) != 2 or len(jobs) != 2 or result["queue"] or result["held_steps"]
            or not result["stop_confirmed"] or result["fault_hold"] or result["fault"] or result["halt"]
            or len(result["boots"]) != 1 or result["charging_motion"] or result["min_soc"] < .10):
        return False
    if result["walking"] != [r["run"]["id"] for r in reports]:
        return False
    arrivals = result["arrivals"]
    if ([a["name"] for a in arrivals] != ["W1", "W2", "HOME"] * 2
            or any(not (a["stopped"] and a["axes"] == 12 and a["physical_m"] <= .2 and a["measured_m"] <= .2)
                   for a in arrivals)):
        return False
    previous = 0
    for job, report in zip(jobs, reports, strict=True):
        run, visits = report["run"], report["visits"]
        if (run["status"] != "SUCCEEDED" or run["item_id"] != job["id"] or run["route_id"] != job["route_id"]
                or not previous <= run["started_at"] <= run["ended_at"] or run["started_at"] < job["scheduled_at"]
                or report["route_evidence"] != "SNAPSHOT" or report["missed"] or report["unfinished"]
                or run["provenance"]["joint_feedback"] != "IF12_GO_SIM_12"
                or [(v["name"], v["result"]) for v in visits] != [
                    ("W1", "INCIDENT"), ("W2", "NORMAL"), ("HOME", "ARRIVED")]
                or not all(v["evidence"] for v in visits[:2])):
            return False
        previous = run["ended_at"]
    if reports[0]["charges"] or len(reports[1]["charges"]) != 1:
        return False
    charge, = reports[1]["charges"]
    return bool(charge["kind"] == "PRE" and charge["initial_soc"] < charge["required_soc"] <= charge["final_soc"]
                and charge["started_at"] <= charge["ended_at"] <= charge["separated_at"] < reports[1]["visits"][0]["at"])
