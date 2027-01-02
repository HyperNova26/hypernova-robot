# SPDX-License-Identifier: Apache-2.0
"""Additional exception flows on the same M32 12-axis SIM, over its public loopback API."""
from hn_patrol.route import CampusMap
from trials.sim_http_trial import summary

EXCEPTIONS = ("early", "frame", "scan", "disconnect")
HOLDS = {"scan": "SCAN_STALE", "disconnect": "DISCONNECTED", "frame": "INSPECTION_UNKNOWN"}


def exception_trial(op, directory, case):
    campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
    op.result.update(case=case, samples=[], reports=[])
    run = op.prepare(campus, 1)
    if case == "early":
        # Cancel a live approach first. Changing direction requires a measured dwell.
        op.wait(lambda x: x["robot"]["x"] >= campus.station[0]+.42, 15)
        op.command("pause")
        s = op.wait(lambda x: x["nav2"]["motion_stopped"] and not x["nav2"]["active"], 16)
        op.sample("paused", s)
        assert s["reason"] == "PAUSED" and s["run_id"] == run and s["phase"] == "HELD"
        op.command("return", run_id=run, expected_queue_version=s["queue_version"])
        s = op.wait(lambda x: x["robot"]["vx"] < 0 or x["phase"] == "HELD", 20)
        op.sample("reverse", s)
        assert s["run_id"] == run and s["attempt"] == 2 and s["robot"]["vx"] < 0, summary(s)
        s = op.wait(lambda x: not x["run_id"] or x["phase"] == "HELD", 30)
        assert s["phase"] == "HELD" and s["reason"] == "EARLY_RETURN" and not s["run_id"] and not s["queue"] and s["nav2"]["motion_stopped"], summary(s)
    else:
        if case == "disconnect":
            # Stop sending heartbeats. Observing the server does not renew the session.
            old = op.token
            s = op.wait(lambda x: not x["session"]["owner"], 8, renew=False)
            op.api("heartbeat", dict(seq=op.seq+1, ticket="expired"), token=old, expect=(403,))
            op.token = op.api("claim", {"operator": "M34 reconnect"})["token"]
            op.result["old_rejected"] = True
        s = op.wait(lambda x: x["phase"] == "HELD", 30)
        op.sample("held", s)
        # The last lease can run out of room for a full 23 ms interval
        # just before the owner expires. Preserve the first stop reason.
        reasons = ("DISCONNECTED", "MOTION_LEASE_EXPIRED") if case == "disconnect" else (HOLDS[case],)
        assert s["reason"] in reasons and s["run_id"] == run, summary(s)
        reason = s["reason"]
        s = op.wait(lambda x: x["nav2"]["motion_stopped"] and not x["nav2"]["active"], 16)
        op.sample("held-still", s)
        if case != "frame":
            assert s["nav2"]["physics"]["terminal"]
            op.result["denied"] = op.denied(s)
            assert op.result["denied"] == "SIM_RESTART_REQUIRED"
        assert not any(summary(s)["command"]) and s["phase"] == s["queue_state"] == "HELD"
    op.result["final"] = op.sample("end" if case == "early" else "held-final", s)
    op.result["pending"] = s["queue"]
    report = op.api("report/"+run)
    assert report["run"]["id"] == run
    assert (report["run"]["status"], report["run"]["reason"]) == (
        ("CANCELED", "EARLY_RETURN") if case == "early" else ("HELD", reason))
    assert [(v["name"], v["result"]) for v in report["visits"]] == ([("W1", "UNKNOWN")] if case == "frame" else [])
    op.result.update(reports=[report], passed=True)
