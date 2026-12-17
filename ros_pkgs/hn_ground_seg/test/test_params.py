# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""설정 파일과 코드 기본값, 토픽·frame 계약(hn_nav2_sim의 Nav2 설정, 시뮬레이터)이 맞는지 봅니다(ROS 없음)."""
from pathlib import Path

import yaml

from hn_ground_seg.core import Params

PKG = Path(__file__).resolve().parents[1]
REPO = PKG.parents[1]


def node_params():
    return yaml.safe_load((PKG / "config" / "ground_seg.yaml").read_text())["hn_ground_seg"]["ros__parameters"]


def test_yaml_core_matches_code_defaults():
    p = node_params()
    default = vars(Params())
    core = {k: p[k] for k in default}
    assert Params.from_dict(core) == Params()
    for k, v in default.items():
        assert (tuple(p[k]) if isinstance(v, tuple) else p[k]) == v, k


def test_topics_and_frames_match_nav2_contract():
    p = node_params()
    nav2 = yaml.safe_load((REPO / "ros_pkgs" / "hn_nav2_sim" / "config" / "nav2_params.yaml").read_text())
    local = nav2["local_costmap"]["local_costmap"]["ros__parameters"]
    lidar = local["obstacle_layer"]["lidar"]
    assert p["obstacle_topic"] == lidar["topic"] == "/lidar/obstacle_points"
    assert p["gravity_frame"] == local["global_frame"] == "odom"
    assert p["base_frame"] == local["robot_base_frame"] == "trunk"
    assert p["grid_radius_m"] >= lidar["obstacle_max_range"]      # 장애물 거리 안은 격자 안
    assert p["input_topic"] == "/lidar/points"
