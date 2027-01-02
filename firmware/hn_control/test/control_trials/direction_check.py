#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Six-key physical test of the SIM drive. No ROS, devices, or live operator input."""
import argparse
import gzip
import json
import math
from pathlib import Path

import numpy as np

from campus_runtime import CampusInputs
from gait_assets import SCENE, validate_assets
from hn_patrol.control import keyboard, stop
from motor_audit import metrics
from motor_loop import bridge
from wire_audit import audit
from robot_world import require
from stop_scenario import Scenario, observer_input
from drive_loop import BOARD, Drive
from sim_bundle import NAV, admit, replay_bundle
from omni_gait import OmniTrot

# Independent of the keyboard mapping under test. Body x is forward, y left.
AXES = {"W": (0, 1), "S": (0, -1), "A": (1, 1), "D": (1, -1), "Z": (2, 1), "X": (2, -1)}
PRESS_TICKS = 70


def displacement(start, end):
    """Express the observed free-body displacement in the initial level frame."""
    def yaw(pose):
        w, x, y, z = pose[3:7]
        return math.atan2(2*(w*z + x*y), 1.-2*(y*y + z*z))

    angle = yaw(start)
    c, s = math.cos(angle), math.sin(angle)
    dx, dy = end[0]-start[0], end[1]-start[1]
    return [float(c*dx+s*dy), float(c*dy-s*dx), math.remainder(yaw(end)-angle, math.tau)]


def check_direction(key, delta):
    """Detect a stationary fixture, axis swaps, excessive drift and reversal."""
    axis, sign = AXES[key]
    require(len(delta) == 3 and all(map(math.isfinite, delta)), "invalid movement")
    require(delta[axis]*sign >= (.15, .07, .2)[axis], "insufficient signed movement")
    if axis == 2:
        require(math.hypot(*delta[:2]) < .08, "turn position drift")
    else:
        require(abs(delta[1-axis]) < .08 and abs(delta[2]) < .25, "translation drift")


def simulate(root, data, campus, binary):
    """The only inputs to the fixture are the key and a synthetic fresh permit."""
    rows, legs = [], []
    with bridge(binary, BOARD, rows) as call:
        drive = Drive(root, data/SCENE, campus.station, call, policy=OmniTrot())

        def step(command, generation, terminal=False):
            xy = drive.world.data.qpos[:2].copy()
            drive.step(command, generation, terminal, 40, 1., manual=bool(generation))
            require(not drive.fault and drive.command == command, "drive rejection or physical hazard")
            require(campus._clear(xy, drive.world.data.qpos[:2]), "outside SIM road")

        def settle():
            for _ in range(250):
                step(stop(), 0)
                if drive.still:
                    return
            raise ValueError("missing 401-sample dwell")

        settle()
        for gen, key in enumerate(AXES, 1):
            pressed, command = keyboard(key, deadman=True)
            require(pressed and drive.still and drive.quiet >= 401, "unsafe generation change")
            initial = drive.world.data.qpos[:7].copy()
            first = drive.seq + 1
            for _ in range(PRESS_TICKS):
                step(command, gen)
                require(drive.generation == gen, "missing command ownership")
            released = drive.seq
            before = displacement(initial, drive.world.data.qpos)
            settle()
            after = displacement(initial, drive.world.data.qpos)
            check_direction(key, before)
            check_direction(key, after)
            legs.append(dict(key=key, generation=gen, command=list(command), first_seq=first,
                             last_seq=released, stopped_seq=drive.seq, quiet_samples=drive.quiet,
                             release_delta=before, stopped_delta=after))

        for _ in range(250):
            step(stop(), 0, True)
        require(drive.still and drive.now-drive.event == 5_000_000, "terminal hold")
        trace = drive.world.trace()
        counts = audit(rows, BOARD, "nominal")
        require(counts["go_replies"] == counts["go_active"] == 12*drive.seq and
                counts["reports"] == drive.seq+1 and counts["completed"] == drive.seq, "partial loop")
        bus_length = len(rows)
        require(call("tick", drive.now)["ok"], "end tick")
        observer = call("assess", drive.now, observer_input(trace, drive.event, drive.halt, Scenario()))
        stats = metrics(trace, drive.event, drive.world.targets)
        require(observer["ok"] and observer["state"] == "SUPPORTED" and observer["samples"] == 4001
                and stats["supported_stop"], "terminal support")
    # The final observation request contains the full physics payload. Its
    # verdict is in the summary, while the bus log ends at the last report.
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False, board=BOARD,
                policy="OmniTrot", robots=1, steps=drive.seq, motions=legs, metrics=stats,
                wire=counts, observer=observer), trace, rows[:bus_length]


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", type=Path, required=True)
    cli.add_argument("--data", type=Path, default=Path.home()/"hypernova-data")
    cli.add_argument("--build", type=Path, required=True)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    folder = args.output
    folder.mkdir(parents=True)
    binaries = {kind: args.build/kind/"loop_bridge" for kind in ("native", "sanitized")}
    admit(args.root, args.root/NAV, binaries["native"], folder, m33=True)
    source = validate_assets(args.root, args.data)
    terrain = args.data/"pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml"
    campus = CampusInputs.prepare(args.data/"nav2_v3", terrain, folder).campus
    source["map_version"] = campus.version
    (folder/"source.json").write_text(json.dumps(source, indent=2)+"\n")
    trial, trace, rows = simulate(args.root, args.data, campus, binaries["native"])
    np.savez_compressed(folder/"physics.npz", **trace)
    with gzip.open(folder/"bus.jsonl.gz", "wt", compresslevel=2) as f:
        for row in rows:
            f.write(json.dumps(row, separators=(",", ":"), allow_nan=False)+"\n")
    (folder/"trial.json").write_text(json.dumps(trial, indent=2, allow_nan=False)+"\n")
    replay_bundle(args.root, binaries["sanitized"], folder, m33=True)
    repeated, trace, rows = simulate(args.root, args.data, campus, binaries["sanitized"])
    with gzip.open(folder/"bus.jsonl.gz", "rt") as f:
        require([json.loads(line) for line in f] == rows, "GO or IF-12 replay mismatch")
    with np.load(folder/"physics.npz", allow_pickle=False) as saved:
        require(set(saved.files) == set(trace) and all(np.array_equal(saved[k], v)
                for k, v in trace.items()), "physics replay mismatch")
    require(json.loads((folder/"trial.json").read_text()) == repeated, "movement or support replay mismatch")
    (folder/"audit.json").write_text(json.dumps(dict(repeated, matched=True), indent=2, allow_nan=False)+"\n")
    print("PASS M33 six-key record/replay", "".join(AXES), trial["steps"], "steps", trial["wire"]["go_replies"],
          "GO responses", trial["observer"]["state"])


if __name__ == "__main__":
    main()
