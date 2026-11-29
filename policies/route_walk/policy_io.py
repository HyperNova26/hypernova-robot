# SPDX-License-Identifier: Apache-2.0
"""정책 입출력 계약(policy_io.yaml) 로더.

Isaac Lab 학습·평가 설정(isaaclab_policy_io.py)과 배포 러너(runner.py)가 같은 이 모듈로 같은 yaml을 읽습니다.
의존성은 numpy와 pyyaml뿐입니다(robot venv에서 그대로 돌아야 하므로 torch·Isaac Lab을 import하지 않습니다).

schema 1(policies/urdf_v0/policy_io.yaml)과 schema 2(policies/urdf_v1/policy_io.yaml, docs/decisions/0005-policy-io-schema-2.md)를 읽습니다.
schema 2는 height map 만드는 방법(height_scan.method), grid 중심 위치(grid.center_offset_m), LiDAR 기억 설정(height_scan.lidar_memory)을 더합니다.
height map 상태 값은 칸마다의 지면 높이 z입니다. gt_raycast는 시뮬레이터가 grid 칸에서 지면을 바로 조회한 값(source height_hits_z),
lidar_memory는 LiDAR 기억으로 만든 값(source height_scan, lidar_memory.py)을 상태 dict에 넣습니다.
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

import numpy as np
import yaml

SUPPORTED_SCHEMAS = (1, 2)
HEIGHT_METHODS = ("gt_raycast", "lidar_memory")
HEIGHT_VALUE = "base_z_minus_hit_z_minus_offset"


class PolicyIOError(ValueError):
    """yaml이 계약을 어기거나, 입력 상태가 계약과 다를 때."""


@dataclass(frozen=True)
class ObsTerm:
    name: str
    dim: int
    source: str
    rel_to: str | None = None  # "default_pos" | "zero" | None


@dataclass(frozen=True)
class PdGroup:
    match: str
    effort_limit_nm: float
    velocity_limit_rad_s: float


class PolicyIO:
    """yaml 한 장에서 파생되는 모든 값. 읽기 전용으로 씁니다."""

    def __init__(self, raw: Mapping, path: Path | None = None):
        self.raw = raw
        self.path = path
        self.schema = raw.get("schema_version")
        if self.schema not in SUPPORTED_SCHEMAS:
            raise PolicyIOError(f"schema_version {self.schema!r} 미지원(지원: {SUPPORTED_SCHEMAS})")

        # --- 조인트 ---
        self.joints: tuple[str, ...] = tuple(raw["joints"]["order"])
        n = len(self.joints)
        if len(set(self.joints)) != n:
            raise PolicyIOError("joints.order에 중복이 있습니다")
        defaults = raw["joints"]["default_pos_rad"]
        if set(defaults) != set(self.joints):
            raise PolicyIOError(f"default_pos_rad 키가 joints.order와 다릅니다: {sorted(set(defaults) ^ set(self.joints))}")
        self.default_pos_by_name = {j: float(defaults[j]) for j in self.joints}
        self.default_pos = np.array([self.default_pos_by_name[j] for j in self.joints], np.float32)

        # --- 주기 ---
        rate = raw["rate"]
        self.sim_dt = float(rate["sim_dt_s"])
        self.decimation = int(rate["decimation"])
        self.policy_dt = float(rate["policy_dt_s"])
        if abs(self.sim_dt * self.decimation - self.policy_dt) > 1e-9:
            raise PolicyIOError(f"policy_dt_s {self.policy_dt} != sim_dt_s*decimation {self.sim_dt * self.decimation}")

        # --- 표준 강체명 ---
        links = raw["robot"]["links"]
        self.root_link = str(links["root"])
        self.foot_links = tuple(links["feet"])
        self.lidar_link = links.get("lidar")             # schema 2: LiDAR 센서 frame(URDF link)
        self.urdf = raw["robot"].get("urdf")             # 저장소 루트 기준 경로
        legs = ("FL", "FR", "RL", "RR")
        want_joints = {f"{leg}_{p}_joint" for leg in legs for p in ("hip", "thigh", "calf")}
        if set(self.joints) != want_joints:
            raise PolicyIOError(f"조인트 이름이 팀 표준 {{FL,FR,RL,RR}}_{{hip,thigh,calf}}_joint와 다릅니다: 차이 {sorted(set(self.joints) ^ want_joints)}")
        if self.root_link != "trunk" or set(self.foot_links) != {f"{leg}_foot" for leg in legs}:
            raise PolicyIOError(f"robot.links가 팀 표준(root trunk, feet {{FL,FR,RL,RR}}_foot)과 다릅니다: {self.root_link}, {self.foot_links}")

        # --- 시뮬레이션 ---
        self.physics_backend = str(raw["simulation"]["physics_backend"])
        if self.physics_backend not in ("physx", "newton"):
            raise PolicyIOError(f"simulation.physics_backend {self.physics_backend!r}는 physx 또는 newton이어야 합니다")

        # --- 행동 ---
        act = raw["action"]
        if act["type"] != "joint_position_target" or int(act["dim"]) != n:
            raise PolicyIOError("action은 joint_position_target이고 dim이 조인트 수와 같아야 합니다")
        self.action_scale = float(act["scale"])
        self.action_clip = None if act.get("clip") is None else tuple(float(v) for v in act["clip"])

        # --- PD ---
        pd = raw["pd"]
        self.kp = float(pd["kp"])
        self.kd = float(pd["kd"])
        self.friction = float(pd.get("friction", 0.0))
        self.pd_groups = tuple(PdGroup(g["match"], float(g["effort_limit_nm"]), float(g["velocity_limit_rad_s"])) for g in pd["groups"])
        self.effort_limit = np.array([self._group_of(j).effort_limit_nm for j in self.joints], np.float32)
        self.velocity_limit = np.array([self._group_of(j).velocity_limit_rad_s for j in self.joints], np.float32)

        # --- 관측 ---
        obs = raw["observations"]
        self.obs_terms = tuple(ObsTerm(t["name"], int(t["dim"]), t["source"], t.get("rel_to")) for t in obs["terms"])
        if len({t.name for t in self.obs_terms}) != len(self.obs_terms):
            raise PolicyIOError("observations.terms 이름이 겹칩니다")
        self.obs_dim = sum(t.dim for t in self.obs_terms)
        if self.obs_dim != int(obs["dim"]):
            raise PolicyIOError(f"observations.dim {obs['dim']} != 항목 합 {self.obs_dim}")

        # --- height scan ---
        hs = raw["height_scan"]
        if hs["value"] != HEIGHT_VALUE or hs["grid"]["ordering"] != "x_fastest":
            raise PolicyIOError("height_scan.value/ordering이 이 로더가 아는 정의와 다릅니다")
        self.hs_offset = float(hs["offset_m"])
        self.hs_clip = tuple(float(v) for v in hs["clip"])
        sx, sy = (float(v) for v in hs["grid"]["size_m"])
        res = float(hs["grid"]["resolution_m"])
        nx, ny = (int(v) for v in hs["grid"]["shape"])
        if nx != round(sx / res) + 1 or ny != round(sy / res) + 1:
            raise PolicyIOError(f"height_scan.grid.shape {[nx, ny]}가 size/resolution과 맞지 않습니다")
        self.hs_size, self.hs_res, self.hs_shape = (sx, sy), res, (nx, ny)
        self.hs_method = str(hs.get("method", "gt_raycast")) if self.schema >= 2 else "gt_raycast"
        if self.schema >= 2 and "method" not in hs:
            raise PolicyIOError("schema 2에는 height_scan.method가 있어야 합니다")
        if self.hs_method not in HEIGHT_METHODS:
            raise PolicyIOError(f"height_scan.method {self.hs_method!r}는 {HEIGHT_METHODS} 중 하나여야 합니다")
        self.hs_center = tuple(float(v) for v in hs["grid"].get("center_offset_m", (0.0, 0.0))) if self.schema >= 2 else (0.0, 0.0)
        if len(self.hs_center) != 2:
            raise PolicyIOError("height_scan.grid.center_offset_m은 [x, y]여야 합니다")
        # GT ray 시작 높이. schema 1은 필수, schema 2(lidar_memory)는 없으면 Isaac Lab 기본(20 m)을 씁니다(시뮬레이터 GT 조회용).
        if "start_height_above_base_m" in hs or self.hs_method == "gt_raycast" and self.schema < 2:
            self.hs_start_height = float(hs["start_height_above_base_m"])
        else:
            self.hs_start_height = 20.0
        self.lidar = self._parse_lidar(hs) if self.hs_method == "lidar_memory" else None
        hs_terms = [t for t in self.obs_terms if t.name == "height_scan"]
        if hs_terms and hs_terms[0].dim != nx * ny:
            raise PolicyIOError(f"height_scan 항목 dim {hs_terms[0].dim} != 격자 {nx}x{ny}")

        # --- 신경망 ---
        net = raw["policy"]["network"]
        if int(net["input_dim"]) != self.obs_dim or int(net["output_dim"]) != n:
            raise PolicyIOError("network input/output 차원이 관측·행동 정의와 다릅니다")
        self.hidden_dims = tuple(int(v) for v in net["hidden_dims"])

    def _parse_lidar(self, hs: Mapping) -> dict:
        """height_scan.lidar_memory를 검사해 dict로 돌려줍니다. 각도는 deg, 길이 m, 시간 s."""
        lm = hs.get("lidar_memory")
        if not isinstance(lm, Mapping):
            raise PolicyIOError("method lidar_memory에는 height_scan.lidar_memory가 있어야 합니다")
        s = lm["sensor"]
        if s.get("ray_alignment") != "base":
            raise PolicyIOError(f"lidar_memory.sensor.ray_alignment {s.get('ray_alignment')!r}는 base만 지원합니다")
        if s.get("frame") != self.lidar_link:
            raise PolicyIOError(f"lidar_memory.sensor.frame {s.get('frame')!r}가 robot.links.lidar {self.lidar_link!r}와 다릅니다")
        if lm.get("cell_value") != "max_z" or lm["unseen_fill"]["type"] != "foot_plane" or lm.get("base_z_source") != self.root_link:
            raise PolicyIOError("lidar_memory의 cell_value/unseen_fill/base_z_source가 이 로더가 아는 정의(max_z, foot_plane, root link)와 다릅니다")
        if abs(self.hs_center[1]) > 1e-12:
            raise PolicyIOError("lidar_memory grid는 앞뒤 offset만 지원합니다(center_offset_m[1] = 0)")
        out = {
            "frame": str(s["frame"]),
            "h_fov_deg": tuple(float(v) for v in s["horizontal_fov_deg"]),
            "v_fov_deg": tuple(float(v) for v in s["vertical_fov_deg"]),
            "h_res_deg": float(s["horizontal_res_deg"]),
            "channels": int(s["channels"]),
            "max_distance_m": float(s["max_distance_m"]),
            "scan_period_s": float(lm["scan_period_s"]),
            "memory_s": float(lm["memory_s"]),
            "foot_radius_m": float(lm["unseen_fill"]["foot_radius_m"]),
            "foot_window_s": float(lm["unseen_fill"]["window_s"]),
        }
        if out["scan_period_s"] <= 0 or out["memory_s"] < out["scan_period_s"] or out["channels"] < 1:
            raise PolicyIOError("lidar_memory의 scan_period_s/memory_s/channels 값이 올바르지 않습니다")
        return out

    # ---------------------------------------------------------------- 조회
    def lidar_ray_directions(self) -> np.ndarray:
        """LiDAR 광선 방향(센서 frame 단위벡터, (R, 3)). Isaac Lab LidarPatternCfg(lidar_pattern)와 같은 순서·값입니다:
        세로 channels개 × 가로 ceil(시야/간격)+1개, 세로가 바깥 반복. 시야가 360°면 가로 마지막 점을 뺍니다."""
        if self.lidar is None:
            raise PolicyIOError("이 yaml은 LiDAR 기억 height map을 쓰지 않습니다")
        lo, hi = self.lidar["h_fov_deg"]
        v = np.deg2rad(np.linspace(*self.lidar["v_fov_deg"], self.lidar["channels"]))
        h = np.linspace(lo, hi, int(np.ceil((hi - lo) / self.lidar["h_res_deg"])) + 1)
        if abs(abs(lo - hi) - 360.0) < 1e-6:
            h = h[:-1]
        vv, hh = np.meshgrid(v, np.deg2rad(h), indexing="ij")
        return np.stack([np.cos(vv) * np.cos(hh), np.cos(vv) * np.sin(hh), np.sin(vv)], -1).reshape(-1, 3)

    def _group_of(self, joint: str) -> PdGroup:
        hits = [g for g in self.pd_groups if re.fullmatch(g.match, joint)]
        if len(hits) != 1:
            raise PolicyIOError(f"조인트 {joint}에 맞는 pd.groups가 {len(hits)}개입니다(정확히 1개여야 함)")
        return hits[0]

    def height_scan_offsets(self, center=None) -> np.ndarray:
        """base 프레임(yaw 정렬)에서 칸 중심의 (x, y). (nx*ny, 2), x가 가장 빠르게 변하는 순서.
        center를 주지 않으면 yaml의 grid.center_offset_m(schema 1은 (0, 0))만큼 옮긴 격자입니다."""
        nx, ny = self.hs_shape
        cx, cy = self.hs_center if center is None else center
        xs = np.linspace(-self.hs_size[0] / 2, self.hs_size[0] / 2, nx) + cx
        ys = np.linspace(-self.hs_size[1] / 2, self.hs_size[1] / 2, ny) + cy
        gx, gy = np.meshgrid(xs, ys)  # indexing="xy": shape (ny, nx), flatten하면 x가 가장 빠름
        return np.stack([gx.ravel(), gy.ravel()], 1).astype(np.float32)

    def height_scan_world_xy(self, base_xy, yaw: float, center=None) -> np.ndarray:
        """지면 높이를 조회할 세계 좌표 (x, y) 187개. 배포 쪽 지도에서 이 점들의 z를 읽어 height_hits_z로 넘깁니다.
        center=(0, 0)이면 몸통 중심 격자입니다(상태 판정기용 GT 조회. schema 2에서도 판정기는 몸통 아래 지면을 봅니다)."""
        c, s = np.cos(yaw), np.sin(yaw)
        off = self.height_scan_offsets(center)
        rot = np.array([[c, -s], [s, c]], np.float32)
        return off @ rot.T + np.asarray(base_xy, np.float32)

    def pd_regex_dict(self, field: str) -> dict[str, float]:
        """Isaac Lab 액추에이터 설정에 넘기는 {정규식: 값} 형태."""
        return {g.match: getattr(g, field) for g in self.pd_groups}

    def to_policy_order(self, by_name: Mapping[str, float], what: str = "값") -> np.ndarray:
        """모터 드라이버 등 다른 순서의 {조인트 이름: 값}을 정책 순서 배열로 바꿉니다. 이름이 모자라거나 남으면 오류입니다."""
        if set(by_name) != set(self.joints):
            raise PolicyIOError(f"{what}의 조인트 이름이 계약과 다릅니다: 차이 {sorted(set(by_name) ^ set(self.joints))}")
        return np.array([by_name[j] for j in self.joints], np.float32)

    # ---------------------------------------------------------------- 변환
    def decode_action(self, action) -> np.ndarray:
        """정규화된 행동 -> 조인트 목표 위치 [rad], 정책 조인트 순서."""
        a = np.asarray(action, np.float32)
        if a.shape != (len(self.joints),):
            raise PolicyIOError(f"action shape {a.shape} != ({len(self.joints)},)")
        if self.action_clip is not None:
            a = np.clip(a, *self.action_clip)
        return self.default_pos + self.action_scale * a

    def build_obs(self, state: Mapping[str, np.ndarray]) -> np.ndarray:
        """원시 상태 dict -> actor 입력 벡터. 항목 순서·상대값·clip은 모두 yaml대로입니다.

        필요한 키는 observations.terms의 source와, height scan이 있으면 base_pos_z입니다.
        잡음은 더하지 않습니다(학습 때 잡음은 training.obs_noise_uniform).
        """
        parts = []
        for t in self.obs_terms:
            if t.source not in state:
                raise PolicyIOError(f"상태에 '{t.source}'가 없습니다(항목 {t.name})")
            v = np.asarray(state[t.source], np.float32).reshape(-1)
            if v.shape[0] != t.dim:
                raise PolicyIOError(f"'{t.source}' 길이 {v.shape[0]} != {t.dim}(항목 {t.name})")
            if t.rel_to == "default_pos":
                v = v - self.default_pos
            if t.name == "height_scan":
                if "base_pos_z" not in state:
                    raise PolicyIOError("height_scan에는 상태의 base_pos_z가 필요합니다")
                v = np.clip(float(np.asarray(state["base_pos_z"]).reshape(-1)[0]) - v - self.hs_offset, *self.hs_clip)
            parts.append(v.astype(np.float32))
        out = np.concatenate(parts)
        assert out.shape == (self.obs_dim,)
        return out


def load_policy_io(path: str | Path) -> PolicyIO:
    path = Path(path)
    with open(path, encoding="utf-8") as f:
        return PolicyIO(yaml.safe_load(f), path)
