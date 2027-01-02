#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Operate the representative patrol through the loopback TLS relay, with no plant access."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time

from hn_patrol.route import CampusMap
from sim_scenarios.patrol_routes import campus_routes
from trials.relay_operator import RelayTrial, Remote
from trials.sim_http_trial import Trial, stopped


class CampusOperator(Remote, Trial):
    def operate(self, campus, out, result):
        self.token = self.api("claim", {"operator": "Campus SIM"})["token"]
        ready = self.wait(lambda s: s["nav2"]["ready"] and s["nav2"]["motion_stopped"]
                          and s["robot"]["camera_fresh"] and stopped(s), 20)
        assert ready["map_version"] == campus.version and not (ready["routes"] or ready["queue"] or ready["runs"])
        saved = []
        for spec in campus_routes(campus):
            receipt = self.command("save", **spec)
            self.command("approve", **receipt)
            saved.append(receipt["route_id"])
        now = self.state()["now"]
        for i, rid in enumerate(saved):
            self.command("enqueue", route_id=rid, scheduled_at=now+5*i)
        jobs = result["jobs"] = self.state()["queue"]
        assert [(j["route_id"], j["scheduled_at"], j["status"]) for j in jobs] == [
            (rid, now+5*i, "PENDING") for i, rid in enumerate(saved)]
        self.command("arm")

        until, held = time.monotonic()+2200, None
        while time.monotonic() < until:
            s = self.state()
            assert s["session"]["mine"] and s["map_version"] == campus.version
            if s["phase"] == "HELD" or s["queue_state"] == "HELD":
                clock = s["nav2"]["clock_s"]
                if held is None:
                    held = clock
                if clock-held >= 2 and stopped(s) and s["nav2"]["motion_stopped"] or clock-held >= 10:
                    break
            elif held is not None:
                raise RuntimeError("automatic restart after hold")
            elif (len(s["runs"]) == 2 and s["phase"] == "IDLE" and not s["run_id"]
                  and stopped(s) and s["nav2"]["motion_stopped"]):
                break
            time.sleep(.15)
        else:
            raise TimeoutError("remote campus patrol timed out")
        result.update(runs=s["runs"], queue=s["queue"], phase=s["phase"], reason=s["reason"],
                      stopped=stopped(s) and s["nav2"]["motion_stopped"])
        result["reports"] = [self.api("report", r["id"]) for r in reversed(s["runs"])]
        # Close the grant before downloading evidence. No implicit renewals for media.
        self.api("release", {})
        self.token = ""
        result["clips"] = []
        for i, report in enumerate(result["reports"]):
            if any(e["kind"] == "INCIDENT" for e in report["events"]):
                folder = out / f"job-{i+1}"
                folder.mkdir()
                result["clips"].append(self.remote.runner.run(
                    self.remote.clip(report, self.remote.metrics["store_id"], folder)))


def main(args):
    with ExitStack() as stack:
        op = CampusOperator(args.url)
        relay = op.remote = RelayTrial(stack, op.port)
        start = time.monotonic()
        result = dict(link=relay.metrics)
        try:
            campus = CampusMap.load(args.map, sim_nogo_yaml=args.map/"sim_nogo.yaml")
            op.operate(campus, args.out, result)
        finally:
            try:
                if op.token and not relay.ws.closed:
                    op.api("release", {}, expect=(200, 403))
                relay.runner.run(relay.ws.close())
            finally:
                relay.metrics["elapsed_s"] = time.monotonic()-start
                with (args.out/"remote.json").open("x") as f:
                    json.dump(result, f, ensure_ascii=False, allow_nan=False)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--url", required=True)
    cli.add_argument("--map", required=True, type=Path)
    cli.add_argument("--out", required=True, type=Path)
    if not __debug__:
        cli.error("enable assertions")
    main(cli.parse_args())
