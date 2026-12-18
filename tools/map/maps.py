#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors.
"""Map version registry (sim_scenes/maps.json): turn a map name into file paths. Standard library only.

  python3 tools/map/maps.py list                                  # names, latest, description
  python3 tools/map/maps.py get v4 nav2_dir --side ctr            # one path (container side)
  python3 tools/map/maps.py shell latest --data-host ~/hypernova-data --repo-host . [--full]   # for run_route.sh (eval)

Names: a key of "maps", or "latest" (the registry's "latest"). Path values start with "repo:" or "data:";
terrain-relative keys (ground_grid, isaac_*) are joined to terrain_dir (terrain_dir_full with --full when it exists).
Container roots: repo /workspace/hypernova, data /data. Override with HN_REPO_CTR / HN_DATA_CTR.
"""
import argparse
import json
import os
import shlex
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
REGISTRY = Path(os.environ.get("HN_MAPS_FILE", REPO / "sim_scenes/maps.json"))
REPO_CTR = os.environ.get("HN_REPO_CTR", "/workspace/hypernova")
DATA_CTR = os.environ.get("HN_DATA_CTR", "/data")
TERRAIN_KEYS = ("ground_grid", "isaac_terrain", "isaac_obstacles", "isaac_scene_fmt")
PATH_KEYS = ("nav2_dir", "sim_nogo", "routes", "terrain_dir", "terrain_dir_full", "mujoco_scene")


class MapError(ValueError):
    pass


def load(path=None):
    with open(path or REGISTRY, encoding="utf-8") as f:
        reg = json.load(f)
    if reg.get("latest") not in reg.get("maps", {}):
        raise MapError(f"registry 'latest' ({reg.get('latest')}) is not a key of 'maps'")
    return reg


def resolve_name(reg, name):
    name = reg["latest"] if name in ("", "latest", None) else name
    if name not in reg["maps"]:
        raise MapError(f"unknown map '{name}'. Known: latest, {', '.join(reg['maps'])}")
    return name


def expand(value, repo_root, data_root):
    """'repo:x' -> repo_root/x, 'data:x' -> data_root/x, '' -> ''."""
    if not value:
        return ""
    for prefix, root in (("repo:", repo_root), ("data:", data_root)):
        if value.startswith(prefix):
            return str(Path(root) / value[len(prefix):])
    raise MapError(f"path '{value}' must start with repo: or data:")


def paths(reg, name, repo_root, data_root, full=False):
    """All paths of one map for one side (host or container). Missing keys give ''."""
    entry = reg["maps"][resolve_name(reg, name)]
    out = {k: expand(entry.get(k, ""), repo_root, data_root) for k in PATH_KEYS}
    terrain = out["terrain_dir_full"] if full and out["terrain_dir_full"] else out["terrain_dir"]
    out["terrain"] = terrain
    for k in TERRAIN_KEYS:
        rel = entry.get(k, "")
        out[k] = str(Path(terrain) / rel) if rel and terrain else ""
    out["frame"] = entry.get("frame", "")
    out["build_hint"] = entry.get("build_hint", "")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--registry", type=Path, default=None)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    g = sub.add_parser("get")
    g.add_argument("name")
    g.add_argument("key")
    g.add_argument("--side", choices=("host", "ctr"), default="host")
    g.add_argument("--data-host", default=os.environ.get("DATA_HOST", str(Path.home() / "hypernova-data")))
    g.add_argument("--full", action="store_true")
    s = sub.add_parser("shell")
    s.add_argument("name")
    s.add_argument("--data-host", default=os.environ.get("DATA_HOST", str(Path.home() / "hypernova-data")))
    s.add_argument("--repo-host", default=str(REPO))
    s.add_argument("--full", action="store_true")
    a = ap.parse_args(argv)
    try:
        reg = load(a.registry)
        if a.cmd == "list":
            for k, v in reg["maps"].items():
                print(f"{k}{' (latest)' if k == reg['latest'] else ''}\t{v.get('description', '')}")
            return 0
        if a.cmd == "get":
            roots = (str(REPO), a.data_host) if a.side == "host" else (REPO_CTR, DATA_CTR)
            p = paths(reg, a.name, *roots, full=a.full)
            if a.key not in p:
                raise MapError(f"unknown key '{a.key}'. Keys: {', '.join(p)}")
            print(p[a.key])
            return 0
        name = resolve_name(reg, a.name)
        host = paths(reg, name, a.repo_host, a.data_host, full=a.full)
        ctr = paths(reg, name, REPO_CTR, DATA_CTR, full=a.full)
        print(f"HN_MAP_NAME={shlex.quote(name)}")
        for k in host:
            if k in ("frame", "build_hint"):
                print(f"HN_MAP_{k.upper()}={shlex.quote(host[k])}")
            else:
                print(f"HN_MAP_{k.upper()}_HOST={shlex.quote(host[k])}")
                print(f"HN_MAP_{k.upper()}_CTR={shlex.quote(ctr[k])}")
        return 0
    except (MapError, OSError, json.JSONDecodeError) as e:
        print(f"maps.py: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
