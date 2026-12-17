# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""cloud.py 시험(ROS 없음). PointField 대신 같은 속성을 가진 객체를 씁니다."""
from types import SimpleNamespace as F

import numpy as np
import pytest

from hn_ground_seg.cloud import FLOAT32, xyz_bytes, xyz_from_fields


def make(pts, extra_before=0, point_step=None, order="xyz", big=False):
    pts = np.asarray(pts, np.float32)
    step = point_step or (extra_before + 16)
    buf = np.zeros((len(pts), step), np.uint8)
    fields = []
    for i, n in enumerate(order):
        off = extra_before + 4 * i
        col = pts[:, "xyz".index(n)].astype(">f4" if big else "<f4")
        buf[:, off:off + 4] = col.view(np.uint8).reshape(-1, 4)
        fields.append(F(name=n, offset=off, datatype=FLOAT32, count=1))
    fields.append(F(name="intensity", offset=extra_before + 12, datatype=FLOAT32, count=1))
    return fields, buf.tobytes(), step


@pytest.mark.parametrize("kw", [{}, {"extra_before": 4, "point_step": 32}, {"order": "zyx"}, {"big": True}])
def test_read_xyz(kw):
    pts = np.random.default_rng(0).normal(size=(100, 3)).astype(np.float32)
    pts[3] = np.nan
    fields, data, step = make(pts, **kw)
    out = xyz_from_fields(fields, data, step, len(pts), kw.get("big", False))
    np.testing.assert_array_equal(out, pts)


def test_roundtrip_and_errors():
    pts = np.arange(12, dtype=np.float32).reshape(4, 3)
    fields = [F(name=n, offset=4 * i, datatype=FLOAT32, count=1) for i, n in enumerate("xyz")]
    np.testing.assert_array_equal(xyz_from_fields(fields, xyz_bytes(pts), 12, 4), pts)
    assert xyz_from_fields(fields, b"", 12, 0).shape == (0, 3)
    with pytest.raises(ValueError):
        xyz_from_fields(fields[:2], xyz_bytes(pts), 12, 4)
    with pytest.raises(ValueError):
        xyz_from_fields([F(name="x", offset=0, datatype=8, count=1)] + fields[1:], xyz_bytes(pts), 12, 4)
