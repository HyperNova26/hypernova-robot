# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""hn_ground_seg.node 연기 시험. rclpy·tf2_ros가 있는 환경에서만 돕니다. 같은 프로세스 안에서 TF·합성 점군을 내고 결과를 받습니다."""
import os
import threading
import time
import uuid

os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")   # 다른 PC와 섞이지 않게(rclpy를 부르기 전에 정해야 함)

import numpy as np  # noqa: E402
import pytest  # noqa: E402

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("tf2_ros")
pytest.importorskip("sensor_msgs.msg")

from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.context import Context  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import PointCloud2, PointField  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

import synthetic as S  # noqa: E402
from hn_ground_seg.cloud import xyz_from_fields  # noqa: E402
from hn_ground_seg.core import OBSTACLE, GroundSegmenter  # noqa: E402
from hn_ground_seg.node import GroundSegNode  # noqa: E402


def tf_msg(stamp, parent, child, T):
    m = TransformStamped()
    m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, parent, child
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (float(v) for v in T[:3, 3])
    R = T[:3, :3]
    w = np.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    q = m.transform.rotation
    q.w, q.x, q.y, q.z = w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)
    return m


def cloud_with_intensity(stamp, frame, pts):
    """ML-X 드라이버처럼 x, y, z, intensity(point_step 16)."""
    m = PointCloud2()
    m.header.stamp, m.header.frame_id = stamp, frame
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate(("x", "y", "z", "intensity"))]
    buf = np.zeros((len(pts), 4), np.float32)
    buf[:, :3] = pts
    buf[:, 3] = 100.0
    m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 16, 16 * len(pts), False
    m.data = buf.tobytes()
    return m


def test_node_publishes_obstacles_with_same_header():
    tag = uuid.uuid4().hex[:8]
    in_topic, out_topic, ground_topic = f"/hn_test_{tag}/points", f"/hn_test_{tag}/obstacles", f"/hn_test_{tag}/ground"
    ctx = Context()
    rclpy.init(context=ctx)
    try:
        seg_node = GroundSegNode(context=ctx, parameter_overrides=[
            Parameter("input_topic", value=in_topic), Parameter("obstacle_topic", value=out_topic),
            Parameter("ground_topic", value=ground_topic), Parameter("publish_ground_points", value=True),
            Parameter("tf_timeout_s", value=0.5)])
        helper = Node(f"hn_test_helper_{tag}", context=ctx)
        got, ground = [], []
        helper.create_subscription(PointCloud2, out_topic, got.append, 5)
        helper.create_subscription(PointCloud2, ground_topic, ground.append, 5)
        pub = helper.create_publisher(PointCloud2, in_topic, 5)
        stb = StaticTransformBroadcaster(helper)

        pts, T_ws, T_wb, name, pw = S.scan(boxes=[("box", (2.0, -0.5, 0.0), (3.0, 0.5, 0.6))], pitch=0.1)
        T_bs = np.linalg.inv(T_wb) @ T_ws
        stamp = helper.get_clock().now().to_msg()
        stb.sendTransform([tf_msg(stamp, "odom", "trunk", T_wb), tf_msg(stamp, "trunk", "mlx_lidar", T_bs)])

        ex = MultiThreadedExecutor(num_threads=2, context=ctx)
        ex.add_node(seg_node)
        ex.add_node(helper)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        try:
            deadline = time.monotonic() + 10.0
            while not got and time.monotonic() < deadline:
                # 정적 TF는 시각과 무관하므로 scan stamp를 그대로 씀
                pub.publish(cloud_with_intensity(stamp, "mlx_lidar", pts))
                time.sleep(0.3)
            assert got, "장애물 점군을 받지 못했습니다"
        finally:
            ex.shutdown()
            th.join(timeout=2.0)
        msg = got[0]
        assert msg.header.frame_id == "mlx_lidar"
        assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (stamp.sec, stamp.nanosec)
        assert msg.point_step == 12 and [f.name for f in msg.fields] == ["x", "y", "z"]
        out = xyz_from_fields(msg.fields, msg.data, msg.point_step, msg.width)
        expect = pts[GroundSegmenter().segment(pts, T_ws, T_wb).labels == OBSTACLE]
        assert len(expect) > 100
        # TF는 quaternion을 거치므로 경계(지면 위 0.15 m 근처) 점 몇 개는 달라질 수 있음
        assert abs(len(out) - len(expect)) <= 0.01 * len(expect) + 2
        assert np.isfinite(out).all()
        assert ground and ground[0].width > 1000
        seg_node.destroy_node()
        helper.destroy_node()
    finally:
        ctx.try_shutdown()


def test_waits_for_late_tf_and_skips_missing():
    """LIO처럼 scan보다 늦게 오는 /tf(odom → trunk)를 tf_timeout_s 안에서 기다려 쓰고, 끝내 없는 시각의 scan은 건너뜁니다."""
    from tf2_ros import TransformBroadcaster

    tag = uuid.uuid4().hex[:8]
    in_topic, out_topic = f"/hn_test_{tag}/points", f"/hn_test_{tag}/obstacles"
    ctx = Context()
    rclpy.init(context=ctx)
    try:
        seg_node = GroundSegNode(context=ctx, parameter_overrides=[
            Parameter("input_topic", value=in_topic), Parameter("obstacle_topic", value=out_topic),
            Parameter("tf_timeout_s", value=0.3)])
        helper = Node(f"hn_test_helper_{tag}", context=ctx)
        got = []
        helper.create_subscription(PointCloud2, out_topic, got.append, 5)
        pub = helper.create_publisher(PointCloud2, in_topic, 5)
        stb, tb = StaticTransformBroadcaster(helper), TransformBroadcaster(helper)
        pts, T_ws, T_wb, _, _ = S.scan(boxes=[("box", (2.0, -0.5, 0.0), (3.0, 0.5, 0.6))])
        t0 = helper.get_clock().now()
        stb.sendTransform([tf_msg(t0.to_msg(), "trunk", "mlx_lidar", np.linalg.inv(T_wb) @ T_ws)])
        ex = MultiThreadedExecutor(num_threads=3, context=ctx)
        ex.add_node(seg_node)
        ex.add_node(helper)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        try:
            time.sleep(0.5)                                     # 구독 연결
            stamps = [(t0.nanoseconds + k * 50_000_000) for k in range(1, 6)]
            for k, ns in enumerate(stamps):
                st = rclpy.time.Time(nanoseconds=ns).to_msg()
                pub.publish(cloud_with_intensity(st, "mlx_lidar", pts))
                time.sleep(0.05)                                # TF가 scan보다 50 ms 늦게 옴
                if k != 2:                                      # 3번째 scan 시각의 TF는 끝내 안 냄
                    tb.sendTransform(tf_msg(st, "odom", "trunk", T_wb))
                time.sleep(0.4)
            time.sleep(0.5)
        finally:
            ex.shutdown()
            th.join(timeout=2.0)
        out_ns = [m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec for m in got]
        assert stamps[2] not in out_ns
        assert {stamps[0], stamps[1], stamps[3], stamps[4]} <= set(out_ns)
        seg_node.destroy_node()
        helper.destroy_node()
    finally:
        ctx.try_shutdown()
