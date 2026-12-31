# SPDX-License-Identifier: Apache-2.0
"""Test the browser side of the live SIM without loading ROS or starting any graph."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from hn_gateway.gateway import Gateway
from hn_gateway.sim_gateway import SimGateway
from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap


class SimGatewayTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.p = Patrol(":memory:", CampusMap.synthetic(), mode="SIM", web_nav2=True)
        self.addCleanup(self.p.close)
        self.obs = Observation(0., 0., control="NONE")
        self.d = SimpleNamespace(
            patrol=self.p, live=True, goal=None, canceling=False, cancel_unconfirmed=False,
            motion=SimpleNamespace(mode=0, generation=0, reason="STOP", active=False),
            diag={"reason": "READY"}, handle=None, actions=0, canceled=0, events=[],
            observation=lambda link, cmd: replace(self.obs, connected=link, command=cmd),
            follow=SimpleNamespace(server_is_ready=Mock(return_value=True)), revoke=Mock())
        self.world = SimpleNamespace(live=True, driver=self.d, commands=[[0., 0., 0., 0.]],
                                     steps=0, docked=False, charging=False, blocked_reason="", step=Mock())
        self.app = SimGateway(self.p, self.world)
        self.app.clock = lambda: self.now
        self.token = self.app.handle("claim", body={"operator": "operator"})["token"]

    def state(self):
        return self.app.handle("state", self.token)

    def arm(self):
        s = self.state()
        return self.app.handle("command", self.token, dict(
            action="arm", request_id="start-001", ticket=s["session"]["ticket"],
            params=dict(run_id=None, expected_queue_version=s["queue_version"])))

    def test_internal_ticket_skips_snapshot_and_keeps_original_expiry(self):
        self.app.snapshot = Mock(side_effect=AssertionError("unnecessary snapshot"))
        self.now += .25
        for invalid in ("", "other", "다른 탭", None):
            self.assertIsNone(self.app._heartbeat_ticket(invalid))
        self.assertFalse(self.app.tickets)
        ticket = self.app._heartbeat_ticket(self.token)
        self.assertEqual(self.app.tickets[ticket], 100.25)
        self.assertEqual(self.app.lease, 101.5)
        self.now += .5
        beat = dict(seq=2, ticket=ticket)
        self.app.handle("heartbeat", self.token, beat)
        self.assertEqual(self.app.lease, 101.75)
        with self.assertRaises(ValueError):
            self.app.handle("heartbeat", self.token, beat)
        self.now = self.app.lease
        self.assertIsNone(self.app._heartbeat_ticket(self.token))
        self.assertIsNone(self.app.token)
        self.assertFalse(self.app.tickets)
        self.app.snapshot.assert_not_called()

    def test_internal_ticket_shares_state_capacity_and_command_invalidation(self):
        browser = self.state()["session"]["ticket"]
        for _ in range(64):
            latest = self.app._heartbeat_ticket(self.token)
        self.assertEqual(len(self.app.tickets), 64)
        self.assertNotIn(browser, self.app.tickets)
        self.assertIn(latest, self.app.tickets)
        for op in ("_heartbeat_ticket", "heartbeat_ticket", "_issue_ticket"):
            with self.assertRaises(ValueError):
                self.app.handle(op, self.token, {})
        self.arm()
        self.assertFalse(self.app.tickets)
        with self.assertRaises(ValueError):
            self.app.handle("heartbeat", self.token, dict(seq=1, ticket=latest))

    def test_mock_and_standalone_world_cannot_drive_live_sim(self):
        with self.assertRaisesRegex(ValueError, "WRONG_ENVIRONMENT"):
            Gateway(self.p, self.world)
        self.d.live = False
        with self.assertRaisesRegex(ValueError, "WRONG_ENVIRONMENT"):
            SimGateway(self.p, self.world)
        for action in ("inject", "teleop"):
            with self.assertRaisesRegex(ValueError, "SIM_CONTROL_UNAVAILABLE"):
                self.app.handle(action, self.token, {})

    def test_latched_receiver_expiry_is_visible_and_blocks_reactivation(self):
        self.d.motion = SimpleNamespace(mode=0, generation=1, reason="STOP", active=False,
                                        issued_ms=100000, expires_ms=100000)
        self.world.lease_trial = SimpleNamespace(fault="MOTION_LEASE_EXPIRED")
        nav = self.state()["nav2"]
        self.assertFalse(nav["ready"])
        self.assertEqual(nav["reason"], self.world.lease_trial.fault)
        for action in ("arm", "resume", "return"):
            with self.assertRaisesRegex(ValueError, "MOTION_LEASE_EXPIRED"):
                self.app._command("request", action, {})

    def test_heartbeat_preserves_screen_time_and_polls_never_renew(self):
        self.now += .25
        ticket = self.state()["session"]["ticket"]
        self.now += .75
        self.app.handle("heartbeat", self.token, dict(ticket=ticket, seq=1))
        self.arm()
        self.d.revoke.assert_not_called()
        self.now += .5
        self.state()
        self.app.tick(.02)
        self.world.step.assert_called_with(connected=True, app_deadline_ms=101750)
        self.d.goal = {"id": "active", "name": "W1"}
        self.now += .25
        self.app.tick(.02)
        self.world.step.assert_called_with(connected=False, app_deadline_ms=0)
        self.d.revoke.assert_called_once()
        self.assertEqual(self.p.state["reason"], "DISCONNECTED")
        self.app.handle("claim", body={"operator": "next"})
        self.assertEqual(self.p.state["queue_state"], "HELD")
        with self.assertRaises(PermissionError):
            self.app.handle("heartbeat", self.token, dict(ticket=ticket, seq=2))

    def test_unconfirmed_or_stale_input_cannot_start(self):
        self.d.cancel_unconfirmed = self.d.canceling = True
        s = self.state()["nav2"]
        self.assertEqual(s["phase"], "CANCEL_UNCONFIRMED")
        self.assertFalse(s["ready"] or s["stopped"])
        with self.assertRaisesRegex(ValueError, "NAV2_CANCELING"):
            self.arm()
        self.d.cancel_unconfirmed = self.d.canceling = False
        self.d.follow.server_is_ready.return_value = False
        with self.assertRaisesRegex(ValueError, "NAV2_UNAVAILABLE"):
            self.arm()
        self.d.follow.server_is_ready.return_value = True
        self.obs = replace(self.obs, soc=None, fault="STATE_STALE", safe=False)
        self.assertIsNone(self.state()["robot"]["soc"])
        with self.assertRaisesRegex(ValueError, "NAV2_NOT_READY"):
            self.arm()
        self.obs = Observation(0., 0., speed=.3)
        with self.assertRaisesRegex(ValueError, "WAIT_FOR_SAFE_STOP"):
            self.arm()
        self.assertEqual(self.p.state["queue_state"], "DISARMED")

    def test_expired_motion_never_displays_as_active(self):
        self.d.motion = SimpleNamespace(mode=1, generation=1, reason="ACTIVE", active=True,
                                        issued_ms=99960, expires_ms=100040)
        self.assertTrue(self.state()["nav2"]["active"])
        self.now += .05
        self.assertFalse(self.state()["nav2"]["active"])

    def test_latest_navigation_fault_prevents_inspection_even_at_rest(self):
        self.p.state.update(phase="INSPECT", since=self.p.clock() - 1.)
        self.obs = replace(self.obs, nav_fault="NAV2_COSTMAP_STALE", stopped=True)
        self.assertTrue(self.obs.still)
        self.p.inspect = Mock()
        self.app.tick(.02)
        self.p.inspect.assert_not_called()
        self.assertFalse(self.state()["nav2"]["ready"])

    def test_pause_or_failed_resume_does_not_clear_a_crossing(self):
        route = self.p.command("route", "save", name="demo", points=self.p.map.demo_points()[0])
        self.p.command("approval", "approve", **route)
        self.p.command("item", "enqueue", route_id=route["route_id"])
        original_version = self.p.state["queue_version"]
        self.arm()
        self.p.tick(self.obs)
        self.p.tick(replace(self.obs, nav_fault="MOVING_OBSTACLE"))
        self.world.crossing = SimpleNamespace(blocked=True)
        self.world.crossing_pending = True
        self.world.crossing_clear = Mock(return_value=False)
        self.p.command("pause1", "pause", run_id=self.p.state["run_id"])
        self.assertEqual(self.p.state["reason"], "PAUSED")
        with self.assertRaisesRegex(ValueError, "MOVING_OBSTACLE"):
            self.app._command("resume-1", "resume", {})
        self.world.crossing.blocked = False
        self.p.tick(self.obs)
        self.assertFalse(self.state()["nav2"]["ready"])
        for action in ("resume", "return"):
            with self.assertRaisesRegex(ValueError, "WAIT_FOR_CLEARANCE"):
                self.app._command("blocked-" + action, action, {})
        self.world.crossing_clear.return_value = True
        # Replay the durable response after eviction from the browser cache.
        self.app.replies.clear()
        self.app.handle("command", self.token, dict(action="arm", request_id="start-001",
                        ticket=self.state()["session"]["ticket"],
                        params=dict(run_id=None, expected_queue_version=original_version)))
        self.assertTrue(self.world.crossing_pending)
        self.assertEqual(self.p.state["queue_state"], "HELD")
        with self.assertRaises(ValueError):
            self.app._command("obsolete", "resume", {"run_id": "old"})
        self.assertTrue(self.world.crossing_pending)
        self.app._command("resume-2", "resume", dict(run_id=self.p.state["run_id"],
                          expected_queue_version=self.p.state["queue_version"]))
        self.assertFalse(self.world.crossing_pending)
        self.assertEqual(self.p.state["attempt"], 2)

    def test_cancel_pending_job_preserves_current_follow_path(self):
        route = self.p.command("save", "save", name="demo", points=self.p.map.demo_points()[0])
        self.p.command("approve", "approve", **route)
        self.p.command("job1", "enqueue", route_id=route["route_id"])
        second = self.p.command("job2", "enqueue", route_id=route["route_id"])
        self.arm()
        self.d.goal = self.p.tick(self.obs)
        self.assertIsNotNone(self.d.goal)
        s = self.state()
        self.app.handle("command", self.token, dict(action="cancel", request_id="cancel-02",
                        ticket=s["session"]["ticket"], params=dict(
                            item_id=second["item_id"], run_id=s["run_id"], expected_queue_version=s["queue_version"])))
        self.d.revoke.assert_not_called()
        self.assertEqual(self.p.state["goal"]["id"], self.d.goal["id"])
