# SPDX-License-Identifier: Apache-2.0
"""Nav2 tracking completion is followed by measured settling and mission verification."""

# Only the free-body drawn-route profile reserves 8 cm of the 20 cm visit
# radius for stopping drift and pose error. Never scale up for larger goals.
CAMPUS_CHECKER = "campus_position_checker"
TRACKING_RADIUS_M = .12
SETTLING_MARGIN_M = .08


def goal_checker(goal, *, measured_joints, drawn_route):
    """Select a position-only checker only when the goal allows it."""
    radius = goal["radius"]
    if (not measured_joints or goal["yaw"] is not None or type(radius) not in (float, int)
            or not TRACKING_RADIUS_M + SETTLING_MARGIN_M <= radius <= .5):
        return "general_goal_checker"
    return CAMPUS_CHECKER if drawn_route else "gait_position_checker"
