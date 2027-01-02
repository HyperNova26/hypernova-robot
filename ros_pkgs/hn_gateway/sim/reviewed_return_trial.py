#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""One fresh M36 --serve SIM only. Operate the short route via a temporary loopback WSS relay."""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import time
from uuid import uuid4

from trials.relay_faults import prepare
from trials.relay_operator import RelayTrial, RemotePatrol
from trials.sim_http_trial import stopped, summary


def trial(op):
    result = op.result
    result.update(polls=[], samples=[], requests=[])
    s = op.claim()
    assert s["nav2"]["system_sim"] and s["nav2"]["drawn_routes"] and not s["runs"] and not s["queue"]
    assert [r["name"] for r in s["routes"]] == ["전정대 두 지점 순찰", "전정대 예약 점검"]
    for route in s["routes"]:
        assert not route["approved"]
        op.command("approve", route_id=route["id"], token=route["token"])
        op.command("enqueue", route_id=route["id"])
    op.command("arm")
    run = op.wait(lambda x: x["run_id"])["run_id"]
    op.inspect_point(run, 1)
    op.wait(lambda x: x["nav2"]["goal"] == "W2" and x["robot"]["vx"] > 0., 25)
    op.command("pause")
    s, params = prepare(op)
    end = s["nav2"]["clock_s"] + .8
    deadline = time.monotonic()+5
    moved = False
    try:
        while s["nav2"]["clock_s"] < end:
            assert time.monotonic() < deadline and s["phase"] == "HELD" and not s["nav2"]["goal"]
            op.manual(s, frame_step=s["camera"]["step"], **params)
            s = op.state()
            moved |= s["teleop"]["active"] and s["robot"]["vx"] > 0
            time.sleep(.01)
    finally:
        op.manual(s, pressed=False, generation=params["generation"])
    assert moved
    s = op.wait(lambda x: x["return_review"] and stopped(x) and x["nav2"]["motion_stopped"]
                and not x["teleop"]["generation"], 18)
    op.sample("review-return", s)
    home = s["return_review"]
    assert s["review_required"] and home["run_id"] == run and not s["return_alignment_required"]
    assert s["phase"] == "HELD" and home["required_soc"] <= s["robot"]["soc"]
    version = dict(run_id=run, expected_queue_version=s["queue_version"])
    denial = op.api("command", dict(action="return", request_id=uuid4().hex,
                                    ticket=s["session"]["ticket"], params=version), expect=(400,))
    assert denial == "RETURN_APPROVAL_REQUIRED" and not op.state()["goal"]
    op.command("return", return_token=home["token"], **version)
    moving = op.wait(lambda x: x["phase"] == "HELD" or x["robot"]["vx"] < 0., 20)
    assert moving["goal"]["kind"] == "RETURN" and moving["run_id"] == run, summary(moving)
    op.sample("early-return", moving)
    step = round(moving["nav2"]["clock_s"]*50)
    s = op.wait(lambda x: x["phase"] == "HELD" or (not x["run_id"] and stopped(x)), 45)
    assert not s["run_id"] and s["queue_state"] == "HELD" and stopped(s), summary(s)
    assert [q["status"] for q in s["queue"]] == ["PENDING"] and len(s["runs"]) == 1
    assert math.dist([s["robot"]["x"], s["robot"]["y"]], s["station"]) <= .2
    op.sample("returned", s)
    # The async writer can still be sealing the last tick when the queue
    # first reaches HELD. Poll the report, never wait inside the controller.
    deadline = time.monotonic() + 3.
    while True:
        report = op.api("report/" + run)
        if report["blackbox"] and report["blackbox"]["sealed"]:
            break
        assert time.monotonic() < deadline, "joint evidence did not close"
        op.state()
        time.sleep(.05)
    assert report["run"]["reason"] == "EARLY_RETURN" and report["run"]["status"] == "CANCELED"
    assert [v["name"] for v in report["visits"]] == ["W1"] and "W2" in report["missed"]
    log = report["blackbox"]
    assert log["sealed"] and not log["dropped"] and log["frames"] == log["last_step"] - log["first_step"] + 1
    frame = op.api(f"report/{run}/joints/{step}")["frame"]
    assert frame["feedback_valid"] and frame["command_valid"] and len(frame["axes"]) == 12
    assert all(math.isfinite(axis[k]) for axis in frame["axes"]
               for k in ("target_rad", "position_rad", "velocity_rad_s", "torque_nm"))
    result.update(passed=True, run_id=run, outcome=report["run"]["reason"], missed=report["missed"],
                  denial=denial, review=home, blackbox=log, returning_frame=frame)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not __debug__ or args.output.exists():
        parser.error("enable assertions and specify a fresh result path")
    with ExitStack() as stack:
        operator = RemotePatrol(args.url)
        remote = operator.remote = RelayTrial(stack, operator.port)
        try:
            trial(operator)
        finally:
            try:
                if operator.token and not remote.ws.closed:
                    operator.api("release", {}, expect=(200, 403))
                remote.runner.run(remote.ws.close())
            finally:
                operator.result.pop("polls", None)
                with args.output.open("x") as out:
                    json.dump(dict(operator.result, relay=remote.metrics), out, ensure_ascii=False,
                              indent=2, allow_nan=False)
