# SPDX-FileCopyrightText: 2026 HYPERNOVA contributors
# SPDX-License-Identifier: Apache-2.0
"""Exercise the localization status Judge without importing ROS. Run with Python 3.12+.

Also checks that the Judge's numbers equal hn_interfaces/msg/LocalizationStatus STATUS_* constants,
read from the .msg file, so a renumbering on either side fails here.
"""
import argparse
import ast
import math
import pathlib
import re
import unittest
from collections import deque

here = pathlib.Path(__file__).parents[1]
path = here / 'adapters' / 'localization_status.py'
msg = here.parents[1] / 'hn_interfaces' / 'msg' / 'LocalizationStatus.msg'
module = ast.parse(path.read_text(encoding='utf-8-sig'))
nodes = [n for n in module.body
         if (isinstance(n, ast.ClassDef) and n.name == 'Judge')
         or (isinstance(n, ast.Assign) and any(getattr(t, 'id', '') == 'STATES' for t in n.targets))]
scope = {'math': math, 'deque': deque}
exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'), scope)
Judge, STATES = scope['Judge'], scope['STATES']


def args(**kw):
    a = argparse.Namespace(scan='', min_rate=5.0, window=2.0, max_speed=5.0, min_dt=0.05,
                           hold=2.0, timeout=1.0)
    a.__dict__.update(kw)
    return a


def feed(j, t0, t1, hz=10.0, x=0.0, v=0.0):
    """Odometry from message time t0 to t1; wall time equals message time here."""
    t = t0
    while t <= t1 + 1e-9:
        j.odom(t, (x + v * (t - t0), 0.0, 0.0), t)
        t += 1.0 / hz
    return t - 1.0 / hz


class CodesTest(unittest.TestCase):
    def test_states_match_message_constants(self):
        consts = dict(re.findall(r'^uint8 STATUS_(\w+) = (\d+)', msg.read_text(encoding='utf-8'), re.M))
        self.assertEqual({n: int(v) for n, v in consts.items()}, {n: i for i, n in enumerate(STATES)})


class JudgeTest(unittest.TestCase):
    def test_acquiring_then_tracking(self):
        j = Judge(args())
        self.assertEqual(j.state(0.0), (0, 'waiting_odom'))
        feed(j, 0.0, 1.0)
        self.assertEqual(j.state(1.0), (0, 'warming_up'))
        t = feed(j, 1.1, 3.0)
        self.assertEqual(j.state(t), (1, 'ok'))

    def test_low_rate_is_degraded(self):
        j = Judge(args())
        t = feed(j, 0.0, 3.0, hz=2.0)
        self.assertEqual(j.state(t), (2, 'low_rate'))

    def test_jump_is_lost_and_held(self):
        j = Judge(args())
        t = feed(j, 0.0, 3.0)
        j.odom(t + 0.1, (10.0, 0.0, 0.0), t + 0.1)
        self.assertEqual(j.state(t + 0.1), (3, 'jump'))
        self.assertEqual(j.state(t + 1.0), (3, 'jump'))   # held although the poses stopped
        self.assertEqual(j.state(t + 1.2)[0], 5)          # timeout is checked before LOST

    def test_close_poses_are_not_a_jump(self):
        j = Judge(args())
        t = feed(j, 0.0, 3.0, v=1.0)
        j.odom(t + 0.001, (t + 0.02, 0.0, 0.0), t + 0.001)   # 2 cm after 1 ms
        self.assertEqual(j.state(t + 0.001), (1, 'ok'))

    def test_scan_stops_is_stale_input(self):
        j = Judge(args(scan='/lidar/points'))
        j.scan(0.0)
        t = feed(j, 0.0, 3.0)
        self.assertEqual(j.state(t), (4, 'no_scan'))

    def test_odometry_stops_is_input_timeout(self):
        j = Judge(args())
        t = feed(j, 0.0, 3.0)
        self.assertEqual(j.state(t + 1.5), (5, 'no_odom'))


if __name__ == '__main__':
    unittest.main()
