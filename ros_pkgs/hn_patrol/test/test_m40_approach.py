# SPDX-License-Identifier: Apache-2.0
"""A yaw target or a narrow visit must never acquire the campus checker."""
import math

import pytest

from hn_patrol.approach import CAMPUS_CHECKER, SETTLING_MARGIN_M, TRACKING_RADIUS_M, goal_checker


@pytest.mark.parametrize("measured,drawn,radius,yaw,expected", [
    (True, True, .20, None, CAMPUS_CHECKER),
    (True, True, .50, None, CAMPUS_CHECKER),
    (True, False, .20, None, "gait_position_checker"),
    (False, True, .20, None, "general_goal_checker"),
    (True, True, .20, 0., "general_goal_checker"),
    (True, True, .25, 1., "general_goal_checker"),
    (True, True, math.nextafter(.20, 0.), None, "general_goal_checker"),
    (True, True, float("nan"), None, "general_goal_checker"),
    (True, True, True, None, "general_goal_checker"),
])
def test_checker_scope(measured, drawn, radius, yaw, expected):
    goal = dict(radius=radius, yaw=yaw)
    assert goal_checker(goal, measured_joints=measured, drawn_route=drawn) == expected
    assert goal == dict(radius=radius, yaw=yaw)


@pytest.mark.parametrize("goal,estimate", [
    ((-47.21, 119.51), (-47.1777003548, 119.412546841)),  # W3, M39 step 4192
    ((-48.46, 119.61), (-48.5212297434, 119.519828953)),  # HOME, M39 step 4710
])
def test_old_reversal_poses_fall_inside_tracking_window(goal, estimate):
    assert .095 < math.dist(goal, estimate) < TRACKING_RADIUS_M
    assert SETTLING_MARGIN_M >= .08 and TRACKING_RADIUS_M + SETTLING_MARGIN_M <= .20
