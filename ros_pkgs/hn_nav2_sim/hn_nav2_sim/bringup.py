# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""Nav2 기동 순서를 강제하고, 띄울 때마다 금지 구역이 모두 막혔는지 검사합니다(G-009).

순서(PR #29 README: 금지 구역 마스크가 비용지도보다 늦게 도착하면 첫 갱신에서 빠져 일부만 반영됨)
  1. lifecycle_manager_filters    filter_mask_server, costmap_filter_info_server
  2. lifecycle_manager_navigation controller_server·planner_server(local·global costmap), behavior_server, bt_navigator, waypoint_follower
  3. lifecycle_manager_map        map_server
각 단계는 lifecycle manager의 STARTUP 서비스가 성공해야(그 노드들이 active) 다음으로 넘어갑니다.
서비스가 보인 직후의 첫 요청이 사라지는 경우가 있어서(Fast DDS 연결이 늦게 맺어질 때. Isaac Lab과 같이 돌릴 때 봄),
응답이 없으면 manager의 is_active로 확인하고 아직 꺼져 있으면 다시 요청합니다.

검사: /keepout_filter_mask에서 통행 불가(100)인 칸이 /global_costmap/costmap에서 모두 lethal(100)인지 봅니다.
마스크는 도로 밖과 지도 밖 전체를 막으므로, 이것이 100%면 "금지 구역·지도 밖 100% 통행 불가"입니다.
global costmap은 지도와 같은 격자(0.1 m, 같은 원점)여야 합니다. 통과하면 0, 실패하면 1로 끝나고, launch가 실패 시 전체를 내립니다.
"""
from __future__ import annotations

import sys
import time

import numpy as np
import rclpy
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

STAGES = ("lifecycle_manager_filters", "lifecycle_manager_navigation", "lifecycle_manager_map")
LETHAL = 100


class Bringup(Node):
    def __init__(self):
        super().__init__("hn_nav2_bringup")
        self.declare_parameter("check", True)
        self.declare_parameter("check_timeout_s", 60.0)
        self.declare_parameter("service_timeout_s", 120.0)
        self.declare_parameter("attempt_timeout_s", 15.0)
        self._mask = self._costmap = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/keepout_filter_mask", lambda m: setattr(self, "_mask", m), latched)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap", self._on_costmap, 1)
        self._map_active_wall = None

    def _on_costmap(self, msg: OccupancyGrid) -> None:
        if self._map_active_wall is not None:      # map_server를 켠 뒤의 비용지도만 봅니다
            self._costmap = msg

    def log(self, text: str) -> None:
        print(f"[NAV2] {text}", flush=True)

    def _call(self, cli, req, timeout: float):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done():
            cli.remove_pending_request(fut)
            return None
        return fut.result()

    def is_active(self, manager: str) -> bool:
        cli = self.create_client(Trigger, f"/{manager}/is_active")
        res = self._call(cli, Trigger.Request(), 5.0) if cli.wait_for_service(timeout_sec=5.0) else None
        self.destroy_client(cli)
        return bool(res and res.success)

    def startup(self, manager: str) -> bool:
        cli = self.create_client(ManageLifecycleNodes, f"/{manager}/manage_nodes")
        timeout = self.get_parameter("service_timeout_s").value
        attempt_s = self.get_parameter("attempt_timeout_s").value
        t0 = time.monotonic()
        if not cli.wait_for_service(timeout_sec=timeout):
            self.log(f"{manager}: 서비스가 {timeout:g} s 안에 나타나지 않았습니다")
            return False
        req = ManageLifecycleNodes.Request()
        req.command = ManageLifecycleNodes.Request.STARTUP
        attempt = 0
        while time.monotonic() - t0 < timeout:
            attempt += 1
            res = self._call(cli, req, attempt_s)
            if res is not None and res.success:
                self.log(f"{manager}: active ({time.monotonic() - t0:.1f} s, 요청 {attempt}번)")
                return True
            if self.is_active(manager):          # 앞 요청이 늦게 처리돼 이미 켜졌거나, 두 번째 STARTUP이 거절된 경우
                self.log(f"{manager}: active ({time.monotonic() - t0:.1f} s, is_active로 확인, 요청 {attempt}번)")
                return True
            if res is not None:                  # 응답은 왔는데 실패: 노드 설정 오류 등
                self.log(f"{manager}: 실패(STARTUP 응답 false, {time.monotonic() - t0:.1f} s)")
                return False
            self.log(f"{manager}: {attempt_s:g} s 동안 응답이 없어 다시 요청합니다")
        self.log(f"{manager}: 실패({timeout:g} s 안에 active가 되지 않음)")
        return False

    def check_keepout(self) -> bool:
        timeout = self.get_parameter("check_timeout_s").value
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.5)
            if self._mask is None or self._costmap is None:
                continue
            m, c = self._mask, self._costmap
            same = (m.info.width, m.info.height) == (c.info.width, c.info.height) and abs(m.info.resolution - c.info.resolution) < 1e-6 \
                and abs(m.info.origin.position.x - c.info.origin.position.x) < 1e-6 and abs(m.info.origin.position.y - c.info.origin.position.y) < 1e-6
            if not same:
                last = (f"격자가 다릅니다: 마스크 {m.info.width}x{m.info.height}@{m.info.resolution} "
                        f"vs 비용지도 {c.info.width}x{c.info.height}@{c.info.resolution}")
                self._costmap = None
                continue
            mask = np.asarray(m.data, np.int16) == LETHAL
            cost = np.asarray(c.data, np.int16)
            blocked = cost[mask] == LETHAL
            frac = float(blocked.mean()) if mask.any() else 0.0
            free_road = float((cost[~mask] == 0).mean()) if (~mask).any() else 0.0
            last = (f"금지 구역·지도 밖 {int(mask.sum()):,}칸 중 {frac * 100:.2f}% 통행 불가, "
                    f"도로 {int((~mask).sum()):,}칸 중 {free_road * 100:.1f}%가 비용 0")
            if frac == 1.0:
                self.log(f"[PASS] {last}")
                return True
            self._costmap = None                       # 다음 비용지도를 기다림(첫 갱신 직후일 수 있음)
        self.log(f"[FAIL] {timeout:g} s 안에 금지 구역이 모두 막히지 않았습니다: {last or '마스크나 비용지도를 받지 못함'}")
        return False


def main(argv=None) -> int:
    rclpy.init(args=argv)
    node = Bringup()
    rc = 0
    try:
        for i, manager in enumerate(STAGES):
            if not node.startup(manager):
                rc = 1
                break
            if manager == "lifecycle_manager_map":
                node._map_active_wall = time.monotonic()
        if rc == 0 and node.get_parameter("check").value:
            rc = 0 if node.check_keepout() else 1
        if rc == 0:
            node.log("준비됨: 목표는 RViz '2D Goal Pose'(frame pair360_map)나 /navigate_to_pose action으로 줍니다")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
