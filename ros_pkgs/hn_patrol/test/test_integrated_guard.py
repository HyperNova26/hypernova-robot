# SPDX-License-Identifier: Apache-2.0
"""Bidirectional corridor and test-runner isolation without ROS or MuJoCo."""
import math
from pathlib import Path
import subprocess

import numpy as np
import pytest

from hn_patrol.localization import ANGLES, MOUNT_X
from hn_patrol.obstacle import CorridorGuard


@pytest.mark.parametrize("angle", [0., math.pi])
@pytest.mark.parametrize("distance,scale", [(.94, 0.), (1.55, .7), (2.06, 1.)])
def test_both_directions_use_body_coordinates(angle, distance, scale):
    ranges = np.full_like(ANGLES, 3.)
    ranges[0 if angle else len(ANGLES)//2] = distance - MOUNT_X*math.cos(angle)
    guard = CorridorGuard(ANGLES, mount_x=MOUNT_X, bidirectional=True)
    assert guard.observe(.1, ranges)
    status = guard.status(.1)
    assert status["speed_scale"] == scale
    assert status["latched"] == (scale == 0.)
    if angle:
        previous = CorridorGuard(ANGLES, mount_x=MOUNT_X)
        assert previous.observe(.1, ranges) and previous.status(.1)["speed_scale"] == 1.


@pytest.mark.parametrize("args", [("teleop",), ("crc", "patrol"), ("--serve", "scan"),
                                  ("--serve", "--port", "70000"), ("--m25",), ("--m24",)])
def test_m26_bad_options_exit_before_build(args, tmp_path):
    script = Path(__file__).with_name("verify_sim.sh")
    outcome = subprocess.run(["/bin/bash", str(script), "--m26", *args],
                             env={"PATH": str(tmp_path)}, capture_output=True, timeout=3)
    assert outcome.returncode == 2 and b"Usage:" in outcome.stderr
