# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""config/sim_nav2.rviz가 nav2_params.yaml의 frame·토픽과 맞는지 봅니다. ROS 없이 pyyaml만 씁니다."""
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parents[1]
RVIZ = yaml.safe_load((HERE / "config" / "sim_nav2.rviz").read_text(encoding="utf-8"))
P = yaml.safe_load((HERE / "config" / "nav2_params.yaml").read_text(encoding="utf-8"))
VM = RVIZ["Visualization Manager"]


def _displays(items):
    for d in items:
        if d["Class"] == "rviz_common/Group":
            yield from _displays(d["Displays"])
        else:
            yield d


DISPLAYS = list(_displays(VM["Displays"]))
TOPICS = {d["Topic"]["Value"]: d for d in DISPLAYS if "Topic" in d}


def _params(*path):
    d = P
    for k in path:
        d = d[k]
    return d["ros__parameters"]


def test_frames_match_nav2():
    g = _params("global_costmap", "global_costmap")
    assert VM["Global Options"]["Fixed Frame"] == g["global_frame"] == _params("bt_navigator")["global_frame"]
    assert VM["Views"]["Current"]["Target Frame"] == g["robot_base_frame"]


def test_goal_tool_and_no_initial_pose():
    tools = {t["Class"]: t for t in VM["Tools"]}
    assert tools["rviz_default_plugins/SetGoal"]["Topic"]["Value"] == "/goal_pose"   # bt_navigator가 구독
    assert "rviz_default_plugins/SetInitialPose" not in tools                         # 위치추정 노드 없음


def test_default_plugins_only():
    classes = [d["Class"] for d in DISPLAYS] + [t["Class"] for t in VM["Tools"]] + [p["Class"] for p in RVIZ["Panels"]]
    assert all(c.startswith(("rviz_default_plugins/", "rviz_common/")) for c in classes), classes


def test_map_topics_match_servers():
    for node in ("map_server", "filter_mask_server", "sim_nogo_server"):
        topic = _params(node)["topic_name"]
        topic = topic if topic.startswith("/") else "/" + topic
        d = TOPICS[topic]
        assert d["Class"] == "rviz_default_plugins/Map" and d["Topic"]["Durability Policy"] == "Transient Local"
    for costmap in ("/global_costmap/costmap", "/local_costmap/costmap"):
        assert TOPICS[costmap]["Topic"]["Durability Policy"] == "Transient Local"


def test_path_topics_are_navfn_and_rpp():
    # NavFn은 /plan, Regulated Pure Pursuit는 /received_global_plan·/lookahead_collision_arc를 냅니다(Jazzy, 2026-11-30 ros2 topic list).
    # /local_plan은 DWB 토픽이라 이 설정에서는 아무도 내지 않습니다.
    assert _params("controller_server")["FollowPath"]["plugin"] == "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    paths = {t for t, d in TOPICS.items() if d["Class"] == "rviz_default_plugins/Path"}
    assert paths == {"/plan", "/received_global_plan", "/lookahead_collision_arc"}


def test_lidar_topics_match_costmap_source():
    src = _params("local_costmap", "local_costmap")["obstacle_layer"]["lidar"]["topic"]
    for t in ("/lidar/points", src):
        assert TOPICS[t]["Class"] == "rviz_default_plugins/PointCloud2"
