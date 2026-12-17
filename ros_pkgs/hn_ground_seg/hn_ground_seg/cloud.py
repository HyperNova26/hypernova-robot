# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""sensor_msgs/PointCloud2 ↔ numpy (ROS 없음, 메시지 모양만 씀). sensor_msgs_py보다 빠르게 x, y, z만 꺼냅니다.

입력은 x, y, z가 FLOAT32인 점군이면 필드 순서·다른 필드(intensity 등)·point_step과 상관없이 읽습니다.
출력은 시뮬레이터(policies/route_walk/sim_nav.py `_cloud`)와 같은 꼴: x, y, z FLOAT32, point_step 12, height 1, is_dense true.
"""
from __future__ import annotations

import numpy as np

FLOAT32 = 7   # sensor_msgs/PointField.FLOAT32


def xyz_from_fields(fields, data, point_step: int, n_points: int, is_bigendian: bool = False) -> np.ndarray:
    """fields: name·offset·datatype·count를 가진 객체 목록(PointField). 반환 (n_points, 3) float32(NaN 그대로)."""
    off = {}
    for f in fields:
        if f.name in ("x", "y", "z"):
            if f.datatype != FLOAT32:
                raise ValueError(f"필드 {f.name}의 datatype {f.datatype}는 지원하지 않습니다(FLOAT32만)")
            off[f.name] = f.offset
    if set(off) != {"x", "y", "z"}:
        raise ValueError(f"x, y, z 필드가 모두 있어야 합니다(있는 것: {sorted(off)})")
    if n_points == 0:
        return np.zeros((0, 3), np.float32)
    end = ">" if is_bigendian else "<"
    dt = np.dtype({"names": ["x", "y", "z"], "formats": [end + "f4"] * 3,
                   "offsets": [off["x"], off["y"], off["z"]], "itemsize": point_step})
    buf = np.frombuffer(memoryview(data), dtype=np.uint8, count=n_points * point_step)
    rec = buf.view(dt)
    if off["y"] == off["x"] + 4 and off["z"] == off["x"] + 8 and not is_bigendian:
        # 흔한 경우(x, y, z 연속): strided view 한 번으로 복사
        raw = np.ndarray((n_points, 3), "<f4", buffer=buf, offset=off["x"], strides=(point_step, 4))
        return np.array(raw, np.float32)
    return np.stack([rec["x"], rec["y"], rec["z"]], 1).astype(np.float32)


def xyz_bytes(pts: np.ndarray) -> bytes:
    """(N,3) → x, y, z FLOAT32 little-endian 연속 바이트(point_step 12)."""
    return np.ascontiguousarray(pts, "<f4").reshape(-1, 3).tobytes()
