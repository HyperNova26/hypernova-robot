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


def remote_evidence(result, remote, reports, store):
    """Check actual wire replies against the reports at query time, even for a held job."""
    link, last = remote["link"], result["last"]
    calls = link["calls"]
    if (link["mode"] != "SIM" or link["profile"] != "loopback" or link["transport"] != "WSS"
            or link["store_id"] != store or calls.get("claim") != 1 or calls.get("release") != 1
            or calls.get("command") != 7 or not calls.get("heartbeat") or not calls.get("state")
            or not reports or calls.get("report") != len(reports) or remote["reports"] != reports
            or remote["runs"] != result["runs"] or remote["queue"] != result["queue"]
            or remote["phase"] != last["phase"] or remote["reason"] != last["reason"]
            or not remote["stopped"] or not last["stopped"] or last["physics"]["feedback_axes"] != 12
            or any(last["command"]) or result["charging_motion"] or len(result["boots"]) != 1):
        return False
    if last["phase"] == "HELD" and (result["held_steps"] < 75 or result["post_hold_motion"] != 0
                                    or result["held_run"] != reports[-1]["run"]["id"]):
        return False
    return clips_complete(remote, reports, store)


def clips_complete(remote, reports, store):
    """Independently match every incident to a full pre/post video."""
    incidents = [(r["run"]["id"], e["id"], e["at"]) for r in reports
                 for e in r["events"] if e["kind"] == "INCIDENT"]
    clips = remote["clips"]
    return ([(c["run_id"], c["event_id"], c["at"]) for c in clips] == incidents
            and all(c.get("complete") is True and c["store_id"] == store and c["kind"] == "INCIDENT" and c["source"] == "SIM"
                    and c["before_ms"] == c["after_ms"] == c["window_ms"] == 5000
                    and type(c["fps"]) is int and c["fps"] > 0 and (c["frames"]-1) == 10*c["fps"] for c in clips))
