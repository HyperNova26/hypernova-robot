# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""nav2_params.yaml이 시뮬레이터 하네스(policies/route_walk/sim_nav.py)의 frame·토픽과 맞는지 봅니다. ROS 없이 pyyaml만 씁니다."""
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parents[1]
P = yaml.safe_load((HERE / "config" / "nav2_params.yaml").read_text(encoding="utf-8"))


def _nodes(d, prefix=""):
    """ros__parameters가 있는 노드 이름과 파라미터를 모두 돌려줍니다(local_costmap/local_costmap처럼 중첩된 것 포함)."""
    for k, v in d.items():
        if not isinstance(v, dict):
            continue
        if "ros__parameters" in v:
            yield prefix + k, v["ros__parameters"]
        yield from _nodes(v, prefix + k + "/")


NODES = dict(_nodes(P))


def test_all_nodes_use_sim_time():
    assert NODES and all(p.get("use_sim_time") is True for p in NODES.values()), [n for n, p in NODES.items() if p.get("use_sim_time") is not True]


def test_frames_match_simulator():
    g = NODES["global_costmap/global_costmap"]
    loc = NODES["local_costmap/local_costmap"]
    assert (g["global_frame"], g["robot_base_frame"]) == ("pair360_map", "trunk")
    assert (loc["global_frame"], loc["robot_base_frame"]) == ("odom", "trunk")
    assert NODES["bt_navigator"]["global_frame"] == "pair360_map" and NODES["bt_navigator"]["odom_topic"] == "/odom"
    assert NODES["controller_server"]["odom_topic"] == "/odom"
    for n in ("map_server", "filter_mask_server"):
        assert NODES[n]["frame_id"] == "pair360_map"


def test_lidar_source_is_obstacle_cloud():
    for n in ("global_costmap/global_costmap", "local_costmap/local_costmap"):
        src = NODES[n]["obstacle_layer"]["lidar"]
        assert src["topic"] == "/lidar/obstacle_points" and src["sensor_frame"] == "mlx_lidar" and src["data_type"] == "PointCloud2"


def test_keepout_filter_and_map_topics():
    g = NODES["global_costmap/global_costmap"]
    assert g["filters"] == ["keepout_filter"] and g["keepout_filter"]["filter_info_topic"] == "/costmap_filter_info"
    assert g["static_layer"]["map_topic"] == "/map"                   # 절대 이름
    assert g["resolution"] == 0.1                                       # 지도·마스크 격자와 같아야 bringup 검사가 칸끼리 비교함
    info = NODES["costmap_filter_info_server"]
    assert info["type"] == 0 and info["mask_topic"] == NODES["filter_mask_server"]["topic_name"]


def test_sim_nogo_layer_is_max_combined():
    g = NODES["global_costmap/global_costmap"]
    assert g["plugins"][:2] == ["static_layer", "sim_nogo_layer"] and g["use_maximum"] is True
    assert g["sim_nogo_layer"]["map_topic"] == NODES["sim_nogo_server"]["topic_name"] == "/sim_nogo_map"


def test_bringup_order_covers_all_lifecycle_nodes():
    managed = NODES["lifecycle_manager_filters"]["node_names"] + NODES["lifecycle_manager_navigation"]["node_names"] \
        + NODES["lifecycle_manager_map"]["node_names"]
    assert NODES["lifecycle_manager_filters"]["node_names"] == ["filter_mask_server", "costmap_filter_info_server"]
    assert NODES["lifecycle_manager_map"]["node_names"] == ["sim_nogo_server", "map_server"]
    assert all(NODES[m]["autostart"] is False for m in ("lifecycle_manager_filters", "lifecycle_manager_navigation", "lifecycle_manager_map"))
    servers = {n for n in NODES if "/" not in n and not n.startswith("lifecycle_manager")}
    assert servers == set(managed), servers ^ set(managed)
