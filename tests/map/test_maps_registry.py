# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors.
"""sim_scenes/maps.json(지도 목록)와 tools/map/maps.py, hn_nav2_sim launch의 지도 이름 해석이 맞는지 확인합니다."""
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
REGISTRY = REPO / "sim_scenes/maps.json"
MAPS_PY = REPO / "tools/map/maps.py"


def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


maps = _load(MAPS_PY, "hn_maps")


def test_registry_latest_is_v4_and_entries_complete():
    reg = maps.load(REGISTRY)
    assert reg["latest"] == "v4"
    for name, entry in reg["maps"].items():
        for key in ("description", "frame", "routes", "terrain_dir", "mujoco_scene", "ground_grid", "isaac_terrain", "isaac_scene_fmt"):
            assert key in entry, (name, key)
        for key in maps.PATH_KEYS:
            value = entry.get(key, "")
            assert value == "" or value.startswith(("repo:", "data:")), (name, key, value)


def test_repo_side_files_exist_for_built_maps():
    """Git에 있는 v3 Nav2 지도·경로는 목록이 가리키는 곳에 있어야 합니다(v4는 build_map_v4.sh 실행 뒤 생김)."""
    p = maps.paths(maps.load(REGISTRY), "v3", str(REPO), "/nonexistent")
    assert Path(p["nav2_dir"], "map.yaml").is_file()
    assert Path(p["nav2_dir"], "keepout_mask.yaml").is_file()
    assert Path(p["routes"]).is_file()


def test_latest_and_full_terrain(tmp_path):
    reg = maps.load(REGISTRY)
    p = maps.paths(reg, "latest", "/r", "/d", full=True)
    assert p["terrain"] == "/d/map_v4/derived_full"
    assert p["ground_grid"] == "/d/map_v4/derived_full/ground_grid.npz"
    assert p["nav2_dir"] == "/r/sim_scenes/map_v4/nav2"
    demo = maps.paths(reg, "demo", "/r", "/d", full=True)
    assert demo["terrain"] == "/d/pair360_demo_frame" and demo["isaac_obstacles"] == ""


def test_unknown_name_and_bad_latest(tmp_path):
    with pytest.raises(maps.MapError):
        maps.resolve_name(maps.load(REGISTRY), "v99")
    bad = tmp_path / "maps.json"
    bad.write_text(json.dumps({"latest": "v9", "maps": {"v1": {}}}))
    with pytest.raises(maps.MapError):
        maps.load(bad)


def test_cli_shell_is_eval_safe(tmp_path):
    out = subprocess.run([sys.executable, str(MAPS_PY), "shell", "latest", "--data-host", str(tmp_path / "data dir"),
                          "--repo-host", str(REPO)], check=True, capture_output=True, text=True).stdout
    env = dict(line.split("=", 1) for line in out.splitlines())
    assert env["HN_MAP_NAME"] == "v4"
    assert env["HN_MAP_TERRAIN_CTR"] == "/data/map_v4/derived"
    assert "'" in env["HN_MAP_TERRAIN_HOST"]  # 공백이 있는 경로는 따옴표로 감쌈


def test_nav2_launch_resolves_like_maps_py():
    launch = REPO / "ros_pkgs/hn_nav2_sim/launch/sim_nav2.launch.py"
    src = launch.read_text(encoding="utf-8")
    ns = {}
    start = src.index("def resolve_map")
    end = src.index("def _resolve_and_check")
    exec("import json, os\nREPO_CTR, DATA_CTR = \"/workspace/hypernova\", \"/data\"\n" + src[start:end], ns)
    reg = maps.load(REGISTRY)
    for name in ("latest", "v4", "v3"):
        key, nav2_dir, nogo = ns["resolve_map"](str(REGISTRY), name, "/r", "/d")
        p = maps.paths(reg, name, "/r", "/d")
        assert key == maps.resolve_name(reg, name)
        assert (nav2_dir, nogo) == (p["nav2_dir"], p["sim_nogo"])
    with pytest.raises(RuntimeError):
        ns["resolve_map"](str(REGISTRY), "demo", "/r", "/d")
