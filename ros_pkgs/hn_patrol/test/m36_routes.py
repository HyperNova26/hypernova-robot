# SPDX-License-Identifier: Apache-2.0
"""Operator inputs for the local M36 trial. Never used to whitelist saved routes."""
INITIAL_SOC = .1225
CAMPUS_SOC = .55


def campus_routes(campus):
    return [dict(name=name, points=points) for name, points in
            zip(("전정대 한 바퀴", "도서관 왕복"), campus.demo_points(), strict=True)]


def first(campus):
    x, y = campus.station
    return dict(name="전정대 두 지점 순찰", points=[
        dict(name="W1", x=x+1.1, y=y+.03, original=[[x+.54, y+.045]], required=True, inspect=True),
        dict(name="W2", x=x+3.65, y=y, original=[[x+2.45, y+.31]], required=True, inspect=True)],
        home=dict(x=x, y=y, original=[[x+1.75, y-.035]]))


def second(campus):
    x, y = campus.station
    return dict(name="전정대 예약 점검", points=[
        dict(name="W3", x=x+1.25, y=y-.10, original=[[x+.62, y-.055]], required=True, inspect=True)],
        home=dict(x=x, y=y, original=[[x+.65, y-.055]]))


def intrusion(campus, case):
    # Sensor fixture only. The review and planner receive no simulator coordinates.
    x, y = campus.station
    if case == "return":
        return [x+1.75, y-.035, .22]
    if case not in ("patrol", "blocked"):
        raise ValueError("no obstruction scheduled")
    return [x+2.45, y+(.31 if case == "blocked" else 1.055), .22]
