# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""core.GroundSegmenter 시험(ROS 없음). 합성 scan(test/synthetic.py)의 정답과 라벨을 비교합니다."""
import math
import time

import numpy as np
import pytest

import synthetic as S
from hn_ground_seg.core import GROUND, INVALID, OBSTACLE, OVERHANG, SPARSE, GroundSegmenter, Params

BOX = ("box", (2.0, -0.5, 0.0), (3.0, 0.5, 0.6))          # 1 x 1 x 0.6 m, 로봇 앞 2~3 m
BOX_NEAR = ("box", (1.3, -0.5, 0.0), (2.3, 0.5, 0.6))     # 몸통이 앞으로 10° 숙여도 보이는 거리


@pytest.fixture(scope="module")
def seg():
    return GroundSegmenter()


def frac(mask_sel, labels, label):
    return float(np.mean(labels[mask_sel] == label)) if mask_sel.any() else float("nan")


def check_box_scene(seg, **pose):
    pts, T_ws, T_wb, name, pw = S.scan(boxes=[BOX_NEAR if pose else BOX], **pose)
    lab = seg.segment(pts, T_ws, T_wb).labels
    box_high = (name == "box") & (pw[:, 2] > 0.2)
    ground = name == "ground"
    assert box_high.sum() > 100, "합성 scan에 박스가 보여야 합니다"
    assert frac(box_high, lab, OBSTACLE) >= 0.95
    assert np.isin(lab[ground], (OBSTACLE, SPARSE)).mean() <= 0.001
    assert frac(ground & (lab != INVALID), lab, GROUND) >= 0.999


def test_flat_box(seg):
    check_box_scene(seg)


def test_ground_behind_occluder_is_ground(seg):
    """폭 0.2 m, 높이 1 m 기둥 뒤 그림자 둘레의 지면: 측정 없는 칸을 건너 키운 지면에서도 지면입니다."""
    pole = ("pole", (2.4, -0.1, 0.0), (2.6, 0.1, 1.0))
    pts, T_ws, T_wb, name, pw = S.scan(boxes=[pole])
    lab = seg.segment(pts, T_ws, T_wb).labels
    behind = (name == "ground") & (pw[:, 0] > 3.0) & (abs(pw[:, 1]) < 1.0)
    assert behind.sum() > 100
    assert frac((name == "pole") & (pw[:, 2] > 0.2), lab, OBSTACLE) >= 0.95
    assert frac(behind & (lab != INVALID), lab, GROUND) == 1.0


@pytest.mark.parametrize("pose", [{"pitch": math.radians(10)}, {"pitch": math.radians(-10)},
                                  {"roll": math.radians(10)}, {"roll": math.radians(-10)}])
def test_body_tilt(seg, pose):
    """걷는 중 몸통 pitch·roll ±10°: TF로 중력 정렬 frame에 옮기므로 결과가 같아야 합니다."""
    check_box_scene(seg, **pose)


@pytest.mark.parametrize("start_x, on_ramp", [(1.5, False), (-3.0, True)])
def test_ramp_8deg_is_ground(seg, start_x, on_ramp):
    """8° 경사로: 앞에서 시작하는 경우와 로봇이 이미 경사로 위(몸통도 8° 들림)인 경우 모두 지면."""
    pose = {"pitch": -math.radians(8)} if on_ramp else {}
    pts, T_ws, T_wb, name, pw = S.scan(terrain=S.ramp(start_x, 8.0), **pose)
    lab = seg.segment(pts, T_ws, T_wb).labels
    on = pw[:, 0] > start_x + 0.3
    assert pw[on, 2].max() > 0.5, "경사로가 0.5 m 넘게 올라가는 곳까지 보여야 합니다"
    assert np.isin(lab, (OBSTACLE, SPARSE)).sum() == 0
    assert frac(on & (lab != INVALID), lab, GROUND) == 1.0


def test_curb_30cm_is_obstacle(seg):
    pts, T_ws, T_wb, name, pw = S.scan(terrain=S.curb(2.0, 0.3))
    lab = seg.segment(pts, T_ws, T_wb).labels
    road = pw[:, 0] < 1.95
    top_near = (pw[:, 0] > 2.0) & (pw[:, 0] < 3.0) & (pw[:, 2] > 0.2)
    assert top_near.sum() > 100
    assert frac(top_near, lab, OBSTACLE) >= 0.9
    assert frac(road & (lab != INVALID), lab, GROUND) == 1.0


def test_side_curb_along_road_is_obstacle(seg):
    """도로를 따라 걷는데 왼쪽 1.0 m에 0.3 m 연석(인도)이 나란히 있는 경우."""
    pts, T_ws, T_wb, name, pw = S.scan(terrain=lambda x, y: np.where(y > 1.0, 0.3, 0.0))
    lab = seg.segment(pts, T_ws, T_wb).labels
    top_near = (pw[:, 1] > 1.0) & (pw[:, 1] < 2.0) & (pw[:, 2] > 0.2) & (pw[:, 0] < 4.0)
    road = pw[:, 1] < 0.95
    assert top_near.sum() > 50
    assert frac(top_near, lab, OBSTACLE) >= 0.9
    assert frac(road & (lab != INVALID), lab, GROUND) == 1.0


def test_overhang_ignored(seg):
    """지면 위 2.5 m 나뭇가지(센서 시야로는 안 보이므로 점을 직접 넣음)는 overhang이고 지면 추정을 바꾸지 않습니다."""
    pts, T_ws, T_wb, name, pw = S.scan()
    base = seg.segment(pts, T_ws, T_wb).labels
    gx, gy = np.meshgrid(np.arange(2.0, 3.5, 0.05), np.arange(-1.0, 1.0, 0.05))
    branch_w = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, 2.5)], 1)
    branch = S.world_to_sensor(branch_w, T_ws)
    lab = seg.segment(np.vstack([pts, branch]), T_ws, T_wb).labels
    assert (lab[len(pts):] == OVERHANG).all()
    assert (lab[:len(pts)] == base).all()


def test_sparse_far_points(seg):
    """5 m 밖은 점의 5 %만 남긴 듬성한 지면과 외딴 잡음 한 점(지면 위 0.5 m, 7 m 앞)."""
    pts, T_ws, T_wb, name, pw = S.scan()
    rng = np.random.default_rng(1)
    far = np.linalg.norm(pw[:, :2], axis=1) > 5.0
    keep = ~far | (rng.random(len(pts)) < 0.05)
    noise = S.world_to_sensor([[7.0, 0.3, 0.5]], T_ws)
    cloud = np.vstack([pts[keep], noise])
    lab = seg.segment(cloud, T_ws, T_wb).labels
    far_kept = far[keep]
    assert far_kept.sum() > 30
    assert frac(far_kept & (lab[:-1] != INVALID), lab[:-1], GROUND) == 1.0
    assert lab[-1] == SPARSE
    one = GroundSegmenter(Params(min_obstacle_points=1)).segment(cloud, T_ws, T_wb).labels
    assert one[-1] == OBSTACLE


def test_invalid_points():
    seg = GroundSegmenter()
    pts, T_ws, T_wb, _, _ = S.scan()
    extra = np.array([[np.nan, 0, 0], [0.1, 0, 0], [30.0, 0, 0]], np.float32)    # NaN, 너무 가까움, 너무 멂
    body = S.world_to_sensor([[0.0, 0.0, 0.25]], T_ws)                          # 몸통 상자 안
    lab = seg.segment(np.vstack([pts, extra, body]), T_ws, T_wb).labels
    assert (lab[-4:] == INVALID).all()
    empty = seg.segment(np.zeros((0, 3), np.float32), T_ws, T_wb)
    assert empty.labels.shape == (0,)


def test_voxel_option_agrees():
    pts, T_ws, T_wb, name, pw = S.scan(boxes=[BOX])
    a = GroundSegmenter().segment(pts, T_ws, T_wb).labels
    b = GroundSegmenter(Params(voxel_m=0.05)).segment(pts, T_ws, T_wb).labels
    assert np.mean(a == b) > 0.97
    box_high = (name == "box") & (pw[:, 2] > 0.2)
    assert frac(box_high, b, OBSTACLE) >= 0.9


def test_world_offset_and_yaw():
    """odom 원점에서 멀고(지도 좌표 수백 m) yaw가 있어도 같은 결과(float32 정밀도 확인)."""
    seg = GroundSegmenter()
    c, s = math.cos(1.0), math.sin(1.0)
    bx, by = 150.0 + 2.5 * c, -80.0 + 2.5 * s
    box = ("box", (bx - 0.5, by - 0.5, 30.0), (bx + 0.5, by + 0.5, 30.6))
    terrain = lambda x, y: np.full_like(x, 30.0)  # noqa: E731
    pts, T_ws, T_wb, name, pw = S.scan(terrain=terrain, boxes=[box], base_xy=(150.0, -80.0), yaw=1.0)
    lab = seg.segment(pts, T_ws, T_wb).labels
    box_high = (name == "box") & (pw[:, 2] > 30.2)
    assert frac(box_high, lab, OBSTACLE) >= 0.95
    assert np.isin(lab[name == "ground"], (OBSTACLE, SPARSE)).sum() == 0


def test_timing_50k_points():
    """약 5만 점(ML-X를 가로 0.2°, 84채널로 촘촘히 흉내) 한 scan의 처리 시간. 목표 < 15 ms(이 PC 기준, Jetson은 미측정)."""
    seg = GroundSegmenter()
    pts, T_ws, T_wb, _, _ = S.scan(terrain=S.curb(4.0, 0.3), boxes=[BOX], dirs=S.ray_dirs(h_n=601, v_n=84),
                                   max_range=12.0)
    pts = np.vstack([pts, pts[: 50000 - len(pts)] + np.float32(0.003)]) if len(pts) < 50000 else pts
    for _ in range(3):
        seg.segment(pts, T_ws, T_wb)
    ts = []
    for _ in range(30):
        t = time.perf_counter()
        seg.segment(pts, T_ws, T_wb)
        ts.append(time.perf_counter() - t)
    med, p95 = np.median(ts) * 1e3, np.percentile(ts, 95) * 1e3
    print(f"\n{len(pts)} points: median {med:.2f} ms, p95 {p95:.2f} ms")
    assert med < 15.0
