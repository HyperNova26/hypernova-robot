#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors.
"""Build map v4 (team handheld LiDAR capture pc_v2 alone) and lay it out in the per-version map layout.

1. Runs the PAIR360 map pipeline (tools/map/1124_pair360_v3/build_pair360_v3.py --map-version map_v4 --sources pc_v2)
   into --build: pc_v2 is placed in pair360_map with the recorded map_v3 transform
   (sim_scenes/map_v4/decisions/pc_v2_to_map.json), steps s01-s09 and s11 (s09 needs the Go2 model).
2. Lays the results out:
     <data root>/map_v4/cloud/        map_v4*.pcd + manifest.json
     <data root>/map_v4/mujoco/       scene.xml, hfields/, trees.json, manifest.json (+ verification.json from s09)
     <data root>/map_v4/derived/      tools/map/hfield_scene_import.py (Isaac meshes around the route, ground_grid.npz)
     <data root>/map_v4/derived/nav2_sim_nogo/   tools/map/sim_nogo_mask.py
     <data root>/map_v4/derived_full/ tools/map/hfield_scene_import.py --margin 1000 (whole map)
     sim_scenes/map_v4/nav2/          map.{yaml,png}, keepout_mask.{yaml,png}, nav2_params.example.yaml, preview.png
     sim_scenes/map_v4/routes.yaml    from hfield_scene_import.py --route-yaml
     sim_scenes/map_v4/checksums.json sha256 of every output, inputs, command and revision
The data root is $HN_DATA_ROOT, else /data inside the team container, else ~/hypernova-data.
Existing outputs are refused (<data root>/map_v4, sim_scenes/map_v4/{nav2,routes.yaml,checksums.json}, --build unless
--reuse-build). Inputs under --data: raw/pc_v2_20261115.pcd and models/unitree_go2/go2.xml (MuJoCo Menagerie).
"""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from zoneinfo import ZoneInfo

REPO = Path(__file__).resolve().parents[3]
PIPELINE = REPO/"tools/map/1124_pair360_v3/build_pair360_v3.py"
IMPORT = REPO/"tools/map/hfield_scene_import.py"
NOGO = REPO/"tools/map/sim_nogo_mask.py"
VERSION = "map_v4"
STEPS = ["s01_inputs", "s02_dynamic", "s03_register", "check_vehicles", "s04_local_fit", "s05_change",
         "s06_merge", "s07_ground", "s08_mesh", "s09_verify", "s11_nav2"]
CLOUD_FILES = [f"{VERSION}.pcd", f"{VERSION}_ground.pcd", f"{VERSION}_obstacle.pcd", f"{VERSION}_removed_dynamic.pcd",
               "manifest.json"]
NAV2_FILES = ["map.yaml", "map.png", "keepout_mask.yaml", "keepout_mask.png"]
NAV2_PARAMS = """# SPDX-License-Identifier: Apache-2.0
# Nav2 (Jazzy) example for map_v4: static map + keep-out filter on pair360_map. Paths are the team container's
# (/workspace/hypernova = repository root); tools/map/1124_pair360_v3/check_nav2_keepout.py overrides yaml_filename.
# Written by tools/map/1218_map_v4/build_map_v4.py; same settings as sim_scenes/pair360_v3/nav2/nav2_params.example.yaml.
map_server:
  ros__parameters:
    yaml_filename: /workspace/hypernova/sim_scenes/map_v4/nav2/map.yaml
    frame_id: pair360_map
filter_mask_server:
  ros__parameters:
    yaml_filename: /workspace/hypernova/sim_scenes/map_v4/nav2/keepout_mask.yaml
    topic_name: /keepout_filter_mask
    frame_id: pair360_map
costmap_filter_info_server:
  ros__parameters:
    type: 0                       # 0 = keep-out
    filter_info_topic: /costmap_filter_info
    mask_topic: /keepout_filter_mask
    base: 0.0
    multiplier: 1.0
global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: pair360_map
      robot_base_frame: base_link
      resolution: 0.1
      track_unknown_space: true
      plugins: [static_layer, inflation_layer]
      filters: [keepout_filter]
      static_layer:
        plugin: nav2_costmap_2d::StaticLayer
        map_subscribe_transient_local: true
        map_topic: /map             # absolute; a relative "map" resolves inside the costmap namespace
      inflation_layer:
        plugin: nav2_costmap_2d::InflationLayer
        inflation_radius: 0.35
        cost_scaling_factor: 5.0
      keepout_filter:
        plugin: nav2_costmap_2d::KeepoutFilter
        enabled: true
        filter_info_topic: /costmap_filter_info
lifecycle_manager_filters:
  ros__parameters:
    autostart: true
    node_names: [filter_mask_server, costmap_filter_info_server]
lifecycle_manager_map:
  ros__parameters:
    autostart: true
    node_names: [map_server]
"""


def default_data_root() -> Path:
    if os.environ.get("HN_DATA_ROOT"):
        return Path(os.environ["HN_DATA_ROOT"])
    if Path("/workspace/hypernova").is_dir() and Path("/data").is_dir():
        return Path("/data")
    return Path.home()/"hypernova-data"


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def files_of(root: Path) -> dict:
    return {p.relative_to(root).as_posix(): {"bytes": p.stat().st_size, "sha256": sha256(p)}
            for p in sorted(root.rglob("*")) if p.is_file()}


def place(src: Path, dst: Path):
    """Hard link when possible (same file system, no second copy of large clouds), else copy."""
    dst.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)


def run(cmd: list[str]):
    print("+", " ".join(map(str, cmd)), flush=True)
    subprocess.run([str(c) for c in cmd], check=True)


def revision() -> dict:
    try:
        head = subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
        dirty = bool(subprocess.run(["git", "-C", str(REPO), "status", "--porcelain", "--", "tools/map", "sim_scenes/map_v4/decisions"],
                                    capture_output=True, text=True, check=True).stdout.strip())
        return {"git_head": head, "tools_or_decisions_modified": dirty}
    except (OSError, subprocess.CalledProcessError):
        return {"git_head": None}


def scrub(text: str, root: Path, scene_dir: Path) -> str:
    """No personal absolute paths in the tracked checksums.json."""
    for path, name in ((root, "<data root>"), (REPO, "<repo>"), (scene_dir, "<scene dir>"), (Path.home(), "~")):
        text = text.replace(str(path), name)
    return text


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data-root", type=Path, default=None, help="data root (default: $HN_DATA_ROOT, /data in the container, ~/hypernova-data)")
    ap.add_argument("--data", type=Path, help="pipeline inputs with raw/ and models/ (default: <data root>/map_inputs)")
    ap.add_argument("--build", type=Path, help="pipeline result folder (default: <data root>/map_v4_build)")
    ap.add_argument("--reuse-build", action="store_true", help="use an existing --build result instead of running the pipeline")
    ap.add_argument("--scene-dir", type=Path, default=REPO/"sim_scenes/map_v4", help="repository folder of this map (default: %(default)s)")
    ap.add_argument("--decisions", type=Path, help="decisions folder (default: <scene dir>/decisions)")
    ap.add_argument("--skip-verify", action="store_true", help="skip s09 (MuJoCo route and Go2 stand check; needs the Go2 model)")
    ap.add_argument("--robot-usd", action="append", default=[], metavar="NAME=PATH", help="passed to hfield_scene_import.py (repeatable)")
    a = ap.parse_args(argv)

    root = (a.data_root or default_data_root()).resolve()
    data = (a.data or root/"map_inputs").resolve()
    build = (a.build or root/f"{VERSION}_build").resolve()
    scene_dir = a.scene_dir.resolve()
    decisions = (a.decisions or scene_dir/"decisions").resolve()
    out = root/VERSION
    exists = [p for p in (out, scene_dir/"nav2", scene_dir/"routes.yaml", scene_dir/"checksums.json") if p.exists()]
    if build.exists() and not a.reuse_build:
        exists.append(build)
    if exists:
        print("Refusing existing output paths (move or delete them first):\n  " + "\n  ".join(map(str, exists)), file=sys.stderr)
        return 2
    if a.reuse_build and not build.is_dir():
        print(f"--reuse-build: {build} does not exist", file=sys.stderr)
        return 2
    started = dt.datetime.now(ZoneInfo("Asia/Seoul"))

    # 1. pipeline
    steps = [s for s in STEPS if not (a.skip_verify and s == "s09_verify")]
    if not a.reuse_build:
        run([sys.executable, PIPELINE, "--map-version", VERSION, "--sources", "pc_v2", "--data", data,
             "--decisions", decisions, "--road", decisions/"road_s009.png", "--out", build, "--steps", *steps])
    mesh, nav2 = build/"mesh_v4", build/"nav2_v4"
    need = [build/VERSION/f for f in CLOUD_FILES] + [mesh/"mujoco/scene.xml", mesh/"mujoco/manifest.json"] + [nav2/f for f in NAV2_FILES]
    missing = [str(p) for p in need if not p.exists()]
    if missing:
        print("Pipeline results missing:\n  " + "\n  ".join(missing), file=sys.stderr)
        return 1

    # 2. data root layout
    for f in CLOUD_FILES:
        place(build/VERSION/f, out/"cloud"/f)
    for src in sorted((mesh/"mujoco").rglob("*")):
        if src.is_file():
            place(src, out/"mujoco"/src.relative_to(mesh/"mujoco"))
    robots = [x for r in a.robot_usd for x in ("--robot-usd", r)]
    run([sys.executable, IMPORT, "--scene", out/"mujoco/scene.xml", "--out", out/"derived",
         "--route-yaml", scene_dir/"routes.yaml", *robots])
    run([sys.executable, IMPORT, "--scene", out/"mujoco/scene.xml", "--out", out/"derived_full", "--margin", "1000", *robots])
    run([sys.executable, NOGO, "--grid", out/"derived/ground_grid.npz", "--out", out/"derived/nav2_sim_nogo"])

    # 3. repository layout (small Nav2 images and yaml; yaml image paths are relative)
    (scene_dir/"nav2").mkdir(parents=True)
    for f in NAV2_FILES:
        shutil.copyfile(nav2/f, scene_dir/"nav2"/f)
    if (nav2/"preview.png").exists():
        shutil.copyfile(nav2/"preview.png", scene_dir/"nav2/preview.png")
    (scene_dir/"nav2/nav2_params.example.yaml").write_text(NAV2_PARAMS, encoding="utf-8")

    def load(p):
        return json.loads(p.read_text(encoding="utf-8")) if p.exists() else None
    cloud_manifest, mesh_manifest = load(out/"cloud/manifest.json"), load(out/"mujoco/manifest.json")
    nav2_manifest, verification = load(nav2/"manifest.json"), load(out/"mujoco/verification.json")
    ground = load(mesh/"ground_surface.json")
    checksums = {
        "note": "map_v4 (team handheld LiDAR pc_v2 alone) built by tools/map/1218_map_v4/build_map_v4.py. Data files are not in "
                "Git; their sha256 are listed under data (paths relative to <data root>/map_v4).",
        "as_of": started.date().isoformat(), "built_at": started.isoformat(timespec="seconds"),
        "command": [Path(__file__).name, *(scrub(str(x), root, scene_dir) for x in (argv if argv is not None else sys.argv[1:]))],
        "python": sys.version.split()[0],
        "revision": revision(), "frame": "pair360_map",
        "inputs": {"pc_v2": (load(build/VERSION/"work/01_inputs.json") or {}).get("pc_v2"),
                   "decisions": files_of(decisions)},
        "summary": {
            "pc_v2_coverage_m2": cloud_manifest and cloud_manifest.get("pc_v2_coverage_m2"),
            "map_rows": cloud_manifest and cloud_manifest["sources"]["pc_v2"].get("map_rows_after_second_pass"),
            "scope_m2": ground and ground["scope"]["area_m2"],
            "nav2_area_m2": nav2_manifest and nav2_manifest["area_m2"],
            "nav2_grid": nav2_manifest and {"size_px": nav2_manifest["size_px"], "origin_xy": nav2_manifest["origin_xy"],
                                            "resolution_m": nav2_manifest["resolution_m"]},
            "reference_path": mesh_manifest and mesh_manifest.get("reference_path"),
            "s09_verification": verification and {k: verification.get(k) for k in
                                                  ("blocked_probes", "probes_without_floor", "go2_stand_along_path")},
            "s09_skipped": a.skip_verify},
        "data": files_of(out),
        "repository": {**{f"nav2/{k}": v for k, v in files_of(scene_dir/"nav2").items()},
                       "routes.yaml": {"bytes": (scene_dir/"routes.yaml").stat().st_size, "sha256": sha256(scene_dir/"routes.yaml")}
                       if (scene_dir/"routes.yaml").exists() else None},
        "build": {"folder": scrub(str(build), root, scene_dir), "nav2_manifest": nav2_manifest},
    }
    (scene_dir/"checksums.json").write_text(json.dumps(checksums, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"map_v4 done: {out} and {scene_dir} (nav2, routes.yaml, checksums.json)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
