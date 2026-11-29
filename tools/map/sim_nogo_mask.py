#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""시뮬레이터의 이동 금지 구역을 Nav2 지도 그림(OccupancyGrid용 PGM + yaml)으로 만듭니다(G-009).

맵 v3의 MuJoCo 장면에는 지형 팀이 넣은 이동 금지 hfield(연석·화단 등을 지면 위 0.1~0.8 m 벽으로 막은 것)가 있고,
세 시뮬레이터 모두 이것을 충돌체로 씁니다. 그런데 Nav2 정적 지도(S-017, sim_scenes/pair360_v3/nav2/map.png)에는 이 층이
들어가지 않아서, Nav2가 시뮬레이터에서는 지나갈 수 없는 홈으로 경로를 낼 수 있습니다(2026-11-30, 경로 A 동쪽 y 184.5 부근).
이 도구는 hfield_scene_import.py가 쓴 ground_grid.npz에서 이동 금지 칸(이동 금지 높이 - 지면 높이 > --min-height)을 골라,
hn_nav2_sim이 global costmap의 두 번째 static layer로 얹을 수 있게 씁니다. S-017 지도는 바꾸지 않습니다.

그림 값: 0(검정) = 이동 금지(점유), 205 = 모름(그 층은 그 칸을 건드리지 않음). 격자는 지면 꼭짓점 하나가 칸 하나이고
(간격 0.1 m), 원점은 꼭짓점 원점에서 반 칸 뺀 값이라 S-017 지도와 같은 격자입니다(pair360_map, m).

  ./docker/hn sim /opt/hn-venv/bin/python /workspace/hypernova/tools/map/sim_nogo_mask.py \\
      --grid /data/pair360_map_v3/derived/ground_grid.npz --out /data/pair360_map_v3/derived/nav2_sim_nogo
출력 폴더가 이미 있으면 거부합니다. numpy만 씁니다.
"""
from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path

import numpy as np

OCCUPIED, UNKNOWN = 0, 205


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--grid", required=True, type=Path, help="ground_grid.npz(z, nogo_z, vertex_x0, vertex_y0, res)")
    ap.add_argument("--out", required=True, type=Path, help="출력 폴더(이미 있으면 거부)")
    ap.add_argument("--min-height", type=float, default=0.05,
                    help="이동 금지 높이가 지면보다 이만큼 [m] 넘게 높으면 금지 칸(막히지 않은 곳은 지면보다 1~7.5 cm 아래)")
    a = ap.parse_args(argv)
    if a.out.exists():
        print(f"출력 폴더가 이미 있습니다: {a.out}", file=sys.stderr)
        return 2
    g = np.load(a.grid)
    need = {"z", "nogo_z", "vertex_x0", "vertex_y0", "res"}
    if not need <= set(g.files):
        print(f"{a.grid}에 {sorted(need - set(g.files))}가 없습니다(hfield_scene_import.py가 만든 격자가 필요합니다)", file=sys.stderr)
        return 2
    res = float(g["res"])
    nogo = (g["nogo_z"].astype(np.float64) - g["z"].astype(np.float64)) > a.min_height
    img = np.where(nogo, OCCUPIED, UNKNOWN).astype(np.uint8)[::-1]      # 그림은 위 줄이 y 최대
    h, w = img.shape
    a.out.mkdir(parents=True)
    pgm = a.out / "sim_nogo.pgm"
    pgm.write_bytes(f"P5\n{w} {h}\n255\n".encode() + img.tobytes())
    ox, oy = float(g["vertex_x0"]) - res / 2, float(g["vertex_y0"]) - res / 2
    sha = hashlib.sha256(a.grid.read_bytes()).hexdigest()
    (a.out / "sim_nogo.yaml").write_text(
        f"# 시뮬레이터 이동 금지 칸(tools/map/sim_nogo_mask.py, --min-height {a.min_height:g} m). 원본 {a.grid.name} sha256 {sha}\n"
        f"image: sim_nogo.pgm\nmode: trinary\nresolution: {res:g}\norigin: [{ox:.3f}, {oy:.3f}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.1\n", encoding="utf-8")
    print(f"이동 금지 {int(nogo.sum()):,}칸 / {nogo.size:,}칸({nogo.mean() * 100:.1f}%), {w}x{h}, 원점 ({ox:.3f}, {oy:.3f}), 간격 {res:g} m → {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
