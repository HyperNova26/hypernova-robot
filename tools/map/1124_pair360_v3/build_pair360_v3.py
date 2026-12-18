#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors.
"""Build PAIR360 map_v3 (merged point cloud), mesh_v3 (MuJoCo terrain) and the Nav2 map from two captures.

Steps live in tools/map/1124_pair360_v3/ (s01..s11); see sim_scenes/pair360_v3/decisions/README.md.
Inputs: --data (point clouds, reviewed S-004 ground, Go2 model; not in Git), --decisions (hand-made
decisions in Git), --road (S-009 road mask for the Nav2 keep-out). Every result goes under --out.

--map-version/--sources pick the source profile (defaults reproduce map_v3 from pc_v1 + pc_v2). map_v4 uses the
team handheld capture alone: `--map-version map_v4 --sources pc_v2` places pc_v2 with the recorded map_v3 transform
(decisions/pc_v2_to_map.json), skips the pc_v1 steps, and needs only raw/pc_v2_20261115.pcd and the Go2 model.
Its --decisions/--road defaults are sim_scenes/map_v4/decisions/. tools/map/1218_map_v4/build_map_v4.sh wraps this.
"""
import argparse
import importlib
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
PACKAGE = Path(__file__).resolve().parent
STEPS = ["s01_inputs", "s02_dynamic", "s03_register", "check_vehicles", "s04_local_fit", "s05_change",
         "s06_merge", "s07_ground", "s08_mesh", "s09_verify", "s10_bundle", "s11_nav2"]
REQUIRED = ["raw/pc_v1_pair360_t1_parking_demo.ply", "raw/pc_v2_20261115.pcd",
            "reviewed/pc_v1_ground_v1/ground_surface.npz", "reviewed/pc_v1_ground_v1_partition/ground.ply",
            "models/unitree_go2/go2.xml"]
REQUIRED_PC_V2_ONLY = ["raw/pc_v2_20261115.pcd", "models/unitree_go2/go2.xml"]
GO2 = "models/unitree_go2/go2.xml"
# Per map version: hand-made decisions and road mask in Git (map_v3 keeps its historical folder).
PROFILES = {"map_v3": (("pc_v1", "pc_v2"), REPO/"sim_scenes/pair360_v3/decisions", REPO/"sim_scenes/pair360_v3/nav2/road_s009.png"),
            "map_v4": (("pc_v2",), REPO/"sim_scenes/map_v4/decisions", REPO/"sim_scenes/map_v4/decisions/road_s009.png")}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", type=Path, default=REPO/"data/pair360_v3", help="input data folder (default: %(default)s)")
    ap.add_argument("--map-version", choices=sorted(PROFILES), default="map_v3",
                    help="map/mesh/nav2 version name of the results (default: %(default)s)")
    ap.add_argument("--sources", nargs="+", choices=["pc_v1", "pc_v2"],
                    help="captures to use (default: the --map-version profile; map_v3 pc_v1 pc_v2, map_v4 pc_v2)")
    ap.add_argument("--decisions", type=Path, help="hand-made decisions (default: the --map-version profile)")
    ap.add_argument("--road", type=Path, help="S-009 road mask PNG (default: the --map-version profile)")
    ap.add_argument("--out", type=Path, default=REPO/"data/pair360_v3_results", help="result folder (default: %(default)s)")
    ap.add_argument("--steps", nargs="+", choices=STEPS, help="run only these steps, in pipeline order")
    ap.add_argument("--cloudcompare", action="store_true",
                    help="also run s10_bundle (needs CloudCompare; set CLOUDCOMPARE to its executable)")
    args = ap.parse_args()
    sources, decisions, road = PROFILES[args.map_version]
    sources = tuple(k for k in ("pc_v1", "pc_v2") if k in (args.sources or sources))
    if "pc_v2" not in sources:
        ap.error("--sources must include pc_v2 (pc_v1 alone is not supported)")
    args.decisions, args.road = args.decisions or decisions, args.road or road

    required = REQUIRED if "pc_v1" in sources else REQUIRED_PC_V2_ONLY
    if args.steps and "s09_verify" not in args.steps:
        required = [p for p in required if p != GO2]
    missing = [p for p in required if not (args.data/p).exists()]
    if missing and (not args.steps or {"s01_inputs", "s02_dynamic"} & set(args.steps)):
        sys.exit("Missing input files under {}:\n  {}".format(args.data, "\n  ".join(missing)))
    os.environ.update(HN_PAIR360_DATA=str(args.data.resolve()), HN_PAIR360_DECISIONS=str(args.decisions.resolve()),
                      HN_PAIR360_ROAD=str(args.road.resolve()), HN_PAIR360_OUT=str(args.out.resolve()),
                      HN_PAIR360_MAP_VERSION=args.map_version, HN_PAIR360_SOURCES=",".join(sources))
    sys.path.insert(0, str(PACKAGE))
    for name in [s for s in STEPS if (s in args.steps if args.steps else s != "s10_bundle" or args.cloudcompare)]:
        start = time.time()
        print(f"== {name}", flush=True)
        importlib.import_module(name).main()
        print(f"== {name} done in {time.time()-start:.0f} s", flush=True)


if __name__ == "__main__":
    main()
