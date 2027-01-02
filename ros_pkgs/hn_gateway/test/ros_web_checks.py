# SPDX-License-Identifier: Apache-2.0
"""Deterministic boundary checks with Jazzy messages and a delayed action endpoint."""
from concurrent.futures import Future
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from action_msgs.msg import GoalStatus
from hn_sim_interfaces.msg import Motion, Request
from hn_patrol.engine import Observation
from hn_patrol.ros_nav import PatrolNav


class LiveNavTest(unittest.TestCase):
    def setUp(self):
        node = Mock()
        node.get_fully_qualified_name.return_value = "/hn_patrol"
        p = Mock(mode="SIM")
        p.tick.return_value = dict(id="w1", run_id="patrol", attempt=1, name="W1",
                                   path=[[0., 0.], [.75, 0.]], x=.75, y=0., yaw=None)
        self.now = 1000
        self.enterContext(patch("hn_patrol.ros_nav.ms", side_effect=lambda: self.now))
        with patch("hn_patrol.ros_nav.ActionClient"):
            self.d = PatrolNav(node, p, 1, live=True)
        self.d.observation = Mock(return_value=Observation(0., 0.))
        self.d._event = Mock()
        self.pending = Future()
        self.d.follow.send_goal_async.return_value = self.pending
        self.d.step(app_deadline_ms=2499)
        self.d.motion = Motion(generation=1, mode=Motion.AUTO)

    def test_only_new_ticket_from_this_generation_can_authorize_a_path(self):
        self.now = 1120
        self.d.step(app_deadline_ms=2499)
        self.d.follow.send_goal_async.assert_not_called()
        self.d.step(app_deadline_ms=2530)
        self.now = 1250
        self.d.step(app_deadline_ms=2530)
        self.d.follow.send_goal_async.assert_called_once()
        submitted = [c.args[0] for c in self.d.requests.publish.call_args_list]
        self.assertEqual([r.issued_ms for r in submitted if r.kind == Request.APP], [1030])
        self.now = 2530
        self.d.step(app_deadline_ms=2530)
        self.assertTrue(self.d.canceling)
        self.assertEqual(self.d.requests.publish.call_args.args[0].kind, Request.STOP)

    def test_late_accept_cannot_release_stop_or_complete_a_visit(self):
        self.now = 1050
        self.d.step(app_deadline_ms=2550)
        self.d.revoke()
        self.assertEqual(self.d.requests.publish.call_args.args[0].kind, Request.STOP)
        self.assertFalse(self.d.cancel_unconfirmed)
        self.now += 1500
        self.d._drain()
        self.assertTrue(self.d.cancel_unconfirmed)
        self.d._event.assert_called_with("cancel unconfirmed")
        with self.assertRaises(RuntimeError):
            self.d.acquire(Motion.AUTO)
        terminal = Future()
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = terminal
        self.pending.set_result(handle)
        self.d._drain()
        self.d._drain()
        handle.cancel_goal_async.assert_called_once()
        self.assertTrue(self.d.canceling)
        terminal.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
        self.d._drain()
        self.d._event.assert_called_with("late terminal ignored")
        self.d.patrol.arrive.assert_not_called()
        self.assertFalse(self.d.canceling or self.d.cancel_unconfirmed or self.d.goal)


if __name__ == "__main__":
    unittest.main()
