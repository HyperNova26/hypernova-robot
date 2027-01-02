#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Record the M23 loop and independently re-run it from disk."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path

import mujoco
import numpy as np

from motor_loop import CASES, episode
from robot_world import require
from policy_physics import check_reference

BOARDS = ("PCBA", "R7")


def dump(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf8")


def load(path):
    return json.loads(path.read_text(encoding="utf8"))


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def run(args):
    assets = check_reference(args.root)
    require(mujoco.__version__ == "3.12.0", "expected MuJoCo 3.12.0")
    if not args.replay:
        args.out.mkdir(parents=True)
        dump(args.out / "source.json", dict(mujoco=mujoco.__version__, numpy=np.__version__,
             assets=assets, bridge_sha256=sha(args.bridge), cases=CASES, boards=BOARDS))
    source = load(args.out / "source.json")
    require(source["assets"] == assets and source["mujoco"] == mujoco.__version__
            and source["numpy"] == np.__version__, "different simulation inputs")
    for board in BOARDS:
        for case in CASES:
            folder = args.out / board / case
            if not args.replay:
                print("record", board, case, flush=True)
                meta, rows, arrays = episode(args.bridge, args.root, board, case)
                folder.mkdir(parents=True)
                dump(folder / "session.json", meta)
                np.savez_compressed(folder / "physics.npz", **arrays)
                # The two builds must produce byte-identical files, including the gzip header.
                with gzip.GzipFile(folder / "bus.jsonl.gz", "wb", compresslevel=3, mtime=0) as stream:
                    for row in rows:
                        line = json.dumps(row, separators=(",", ":"), allow_nan=False)
                        stream.write((line + "\n").encode("utf8"))
    from motor_audit import verify
    results = {}
    for board in BOARDS:
        results[board] = {}
        for case in CASES:
            folder = args.out / board / case
            meta = load(folder / "session.json")
            require((meta["board"], meta["case"]) == (board, case), "wrong recording")
            with gzip.open(folder / "bus.jsonl.gz", "rt") as stream:
                rows = [json.loads(line) for line in stream]
            with np.load(folder / "physics.npz", allow_pickle=False) as archive:
                arrays = dict(archive)
            result = verify(args.root, meta, rows, arrays)
            result["sha256"] = {name: sha(folder / name) for name in
                                ("bus.jsonl.gz", "physics.npz", "session.json")}
            if board == "R7":
                other = results["PCBA"][case]
                require(result["sha256"]["physics.npz"] == other["sha256"]["physics.npz"] and
                        result["metrics"] == other["metrics"], "board-dependent physics")
            results[board][case] = result
            print("verified", board, case, result["outcome"], result["metrics"]["quiet_s"], flush=True)
    summary = dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                   boards=results, verified=len(BOARDS) * len(CASES))
    if args.replay:
        require(load(args.out / "summary.json") == summary, "summary mismatch")
    else:
        dump(args.out / "summary.json", summary)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", required=True, type=Path)
    cli.add_argument("--bridge", type=Path)
    cli.add_argument("--out", required=True, type=Path)
    cli.add_argument("--replay", action="store_true")
    opts = cli.parse_args()
    if opts.replay == bool(opts.bridge):
        cli.error("choose either --bridge for a new run or --replay for archived evidence")
    run(opts)
