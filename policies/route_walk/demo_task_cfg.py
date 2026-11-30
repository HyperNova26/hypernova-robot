# SPDX-License-Identifier: Apache-2.0
"""PAIR360 지형만 얹은 Rough 재생·평가용 환경(학습용이 아님). 로봇 버전마다 클래스가 하나씩 있습니다.

로봇·액추에이터·접촉·height scanner 설정은 각 버전의 env.py(policies/urdf_v0/env.py, policies/urdf_v1/env.py)를 그대로 쓰고,
지형만 USD 충돌 메시로 바꿉니다(지형·장애물 파일은 재생기의 --hn-terrain-usd, --hn-obstacles-usd).
v1은 배포용 정책(Rough-Lidar, LiDAR 기억 height map)의 과제를 씁니다. LiDAR 광선도 height scanner처럼 지형(/World/ground)에만 맞습니다.
Nav2 연결(G-009): 재생기가 환경 변수로 넘기면 박스 장애물(HN_NAV_BOXES, 충돌 있음)과 Nav2용 점군 센서(HN_NAV_LIDAR, v1만)를 더합니다.
점군 센서는 정책 LiDAR와 같은 자리·시야에 달고 지형, 장애물·나무, 박스에 모두 맞습니다(맞은 대상 번호로 지면과 장애물을 나눔).
좌표는 지형 파일의 좌표 그대로입니다. env origin (0, 0, 0)은 그 좌표의 원점이고 로봇은 재생기가 시작점으로 옮깁니다.
기본 지형(MAP=v3, pair360_map 좌표)은 docs/decisions/0006-pair360-map-frame.md, 예전 데모 지형(MAP=demo)은 0003을 따릅니다.
"""
import copy
import json
import math
import os

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg
from isaaclab.sensors import MultiMeshRayCasterCfg, patterns
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass

from policies.urdf_v0.env import HnGo2V0RoughEnvCfg
from policies.urdf_v1.env import HnHyperV1RoughLidarEnvCfg

DATA = os.environ.get("HN_DEMO_DATA", "/data")   # 컨테이너 안 데이터 폴더(호스트 HN_DATA_DIR)
# 지형 충돌 메시(Git 밖). 재생기의 --hn-terrain-usd(환경 변수 HN_TERRAIN_USD)로 바꿉니다. 기본은 예전 데모 지형(데모 프레임).
DEFAULT_TERRAIN_USD = f"{DATA}/pair360_demo_frame/isaac/ground_collision_demo.usdc"


def _use_demo_terrain(cfg) -> None:
    terrain_usd = os.environ.get("HN_TERRAIN_USD", DEFAULT_TERRAIN_USD)
    cfg.scene.terrain = TerrainImporterCfg(prim_path="/World/ground", terrain_type="usd", usd_path=terrain_usd)
    # 이동 금지 장애물과 나무: 충돌만 하고 height scanner(/World/ground만 봄)에는 안 보입니다. MuJoCo의 group 0(지면) 밖 충돌 geom과 같은 역할.
    obstacles_usd = os.environ.get("HN_OBSTACLES_USD")
    if obstacles_usd:
        cfg.scene.obstacles = AssetBaseCfg(prim_path="/World/obstacles", spawn=sim_utils.UsdFileCfg(usd_path=obstacles_usd))
    cfg.curriculum.terrain_levels = None  # 지형 생성기가 없으므로 난이도 curriculum 끔
    # 박스 장애물(회피 시험용): [[x, y, 중심 z, sx, sy, sz, yaw rad], ...]. 정적 충돌체이고 height scanner·정책 LiDAR(/World/ground만 봄)에는 안 보입니다.
    for i, (x, y, zc, sx, sy, sz, yaw) in enumerate(json.loads(os.environ.get("HN_NAV_BOXES", "[]"))):
        setattr(cfg.scene, f"nav_box_{i + 1:02d}", AssetBaseCfg(
            prim_path=f"/World/NavBoxes/box_{i + 1:02d}",
            spawn=sim_utils.CuboidCfg(size=(sx, sy, sz), collision_props=sim_utils.CollisionPropertiesCfg(),
                                      visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.95, 0.55, 0.1))),
            init_state=AssetBaseCfg.InitialStateCfg(pos=(x, y, zc), rot=(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))))   # (x, y, z, w)


def _use_nav_lidar(cfg, lidar_prim: str) -> None:
    """Nav2용 점군 센서(nav_lidar). HN_NAV_LIDAR = {"h_fov_deg", "v_fov_deg", "h_res_deg", "channels", "max_distance_m"}."""
    p = json.loads(os.environ.get("HN_NAV_LIDAR", "null") or "null")
    if not p:
        return
    targets = ["/World/ground"]                                   # 대상 0 = 지면(하네스가 이 번호로 지면 점을 가림)
    if os.environ.get("HN_OBSTACLES_USD"):
        targets.append("/World/obstacles")
    if json.loads(os.environ.get("HN_NAV_BOXES", "[]")):
        targets.append("/World/NavBoxes")
    cfg.scene.nav_lidar = MultiMeshRayCasterCfg(
        prim_path=lidar_prim, ray_alignment="base", max_distance=p["max_distance_m"], update_mesh_ids=True,
        pattern_cfg=patterns.LidarPatternCfg(channels=p["channels"], vertical_fov_range=tuple(p["v_fov_deg"]),
                                             horizontal_fov_range=tuple(p["h_fov_deg"]), horizontal_res=p["h_res_deg"]),
        mesh_prim_paths=targets, update_period=0.0, debug_vis=False)


@configclass
class HnGo2V0DemoRoughEnvCfg(HnGo2V0RoughEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        _use_demo_terrain(self)


@configclass
class HnHyperV1DemoRoughEnvCfg(HnHyperV1RoughLidarEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        _use_demo_terrain(self)
        # v1 Rough는 몸통-바닥 접촉 센서의 filter를 지형 생성기 메시 경로(/World/ground/terrain/mesh)로 잡습니다.
        # 데모는 지형을 USD로 바꿔 그 경로가 없으므로, 이 센서와 이를 읽는 종료 조건을 함께 끕니다(재생기는 종료 조건을 쓰지 않습니다).
        self.scene.base_ground_contact = None
        self.terminations.base_contact = None
        # 상태 판정기(hn_robot_state)는 몸통 바로 아래 지면을 봅니다. 정책 grid(GT scanner)는 앞으로 0.45 m 옮겨져 있으므로,
        # 같은 모양의 몸통 중심 GT scanner를 하나 더 둡니다(재생기가 height_hits_z로 씀. MuJoCo·Isaac Sim의 몸통 중심 조회와 같은 역할).
        self.scene.state_scanner = copy.deepcopy(self.scene.height_scanner)
        self.scene.state_scanner.offset.pos = (0.0, 0.0, self.scene.height_scanner.offset.pos[2])
        _use_nav_lidar(self, self.scene.mlx_lidar.prim_path)
