# SPDX-License-Identifier: Apache-2.0
"""Exercise the actual patrol SQLite store, simulator and browser session boundary."""
import itertools
import unittest

from hn_gateway.gateway import Gateway
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


class GatewayTest(unittest.TestCase):
    def setUp(self):
        self.now = 1000.
        self.ids = itertools.count(1)
        self.patrol = Patrol(":memory:", CampusMap.synthetic())
        self.addCleanup(self.patrol.close)
        self.sim = Simulator(self.patrol)
        self.sim.seed_demo()
        self.app = Gateway(self.patrol, self.sim, speed=8, clock=lambda: self.now)
        self.token = self.app.handle("claim", body={"operator": "점검자"})["token"]
        self.app.tick(.05)

    def request(self, op, **data):
        return self.app.handle(op, self.token, data)

    def ticket(self):
        return self.request("state")["session"]["ticket"]

    def command(self, action, **params):
        # Same request context as a browser action from the current snapshot.
        controls = ("arm", "pause", "resume", "return", "cancel")
        if action in controls:
            params.setdefault("run_id", self.patrol.state["run_id"])
        if (action in controls + ("enqueue", "reorder", "schedule", "unschedule", "delete")
                or (action == "save" and "route_id" in params)):
            params.setdefault("expected_queue_version", self.patrol.state["queue_version"])
        return self.request("command", request_id=f"test-{next(self.ids):05}", action=action,
                            params=params, ticket=self.ticket())

    def move(self, seq, pressed=True, ticket=None, vx=.4):
        return self.request("teleop", seq=seq, ticket=ticket or self.ticket(),
                            vx=vx, vy=0., wz=0., pressed=pressed)

    def test_readers_cannot_command_or_renew_the_owner_lease(self):
        self.command("enqueue", route_id=1)
        self.command("arm")
        self.app.tick(.05)
        self.assertEqual(self.patrol.state["queue_state"], "ARMED")
        self.assertFalse(self.app.handle("state")["session"]["mine"])
        self.assertIsNone(self.app.handle("state")["session"]["ticket"])
        with self.assertRaises(ValueError):
            self.app.handle("claim", body={"operator": "다른 탭"})
        for op in ("heartbeat", "command", "teleop", "inject", "release"):
            with self.assertRaises(PermissionError):
                self.app.handle(op, "wrong", {})
        self.now += 1.49
        self.assertTrue(self.request("state")["session"]["mine"])
        self.now += .01
        self.app.tick(.05)
        self.assertEqual(self.patrol.state["queue_state"], "HELD")
        self.assertEqual(self.patrol.state["reason"], "DISCONNECTED")
        replacement = self.app.handle("claim", body={"operator": "새 탭"})["token"]
        self.assertNotEqual(self.token, replacement)
        with self.assertRaises(PermissionError):
            self.request("heartbeat", seq=2, ticket=self.ticket())
        self.app.tick(.05)
        self.assertEqual(self.patrol.state["queue_state"], "HELD")

    def test_heartbeat_uses_original_ticket_time_and_increasing_sequence(self):
        self.now += .5
        ticket = self.ticket()
        self.now += .5
        self.request("heartbeat", seq=2, ticket=ticket)
        with self.assertRaises(ValueError):
            self.request("heartbeat", seq=2, ticket=self.ticket())
        self.now += 1.
        self.assertFalse(self.request("state")["session"]["mine"])

    def test_retry_and_queue_version(self):
        params = {"route_id": 1, "expected_queue_version": self.patrol.state["queue_version"]}
        req = dict(request_id="12345678", action="enqueue", params=params, ticket=self.ticket())
        first = self.request("command", **req)
        self.assertEqual(self.request("command", **req), first)
        self.assertEqual(len(self.request("state")["queue"]), 1)
        with self.assertRaises(ValueError):
            self.request("command", **dict(req, params={"route_id": 2}))
        with self.assertRaisesRegex(ValueError, "QUEUE_VERSION"):
            self.command("enqueue", **params)
        self.command("stop")
        with self.assertRaises(ValueError):
            self.request("command", action="arm", request_id="stale-arm", ticket=req["ticket"])

    def test_replacing_gateway_keeps_queue_receipt_but_retires_motion_and_fault_ids(self):
        enqueue = dict(request_id="enqueue-once", action="enqueue", ticket=self.ticket(),
                       params=dict(route_id=1, expected_queue_version=self.patrol.state["queue_version"]))
        receipt = self.request("command", **enqueue)
        arm = dict(request_id="arm-once", action="arm", ticket=self.ticket(),
                   params=dict(run_id=None, expected_queue_version=self.patrol.state["queue_version"]))
        self.request("command", **arm)
        stimulus = dict(request_id="inject-once", action="clear", ticket=self.ticket())
        self.request("inject", **stimulus)

        self.app = Gateway(self.patrol, self.sim, clock=lambda: self.now)
        self.token = self.app.handle("claim", body={"operator": "교대자"})["token"]
        self.assertEqual(self.request("command", **enqueue), receipt)
        for op, request in (("command", arm), ("inject", stimulus)):
            with self.subTest(op=op), self.assertRaisesRegex(ValueError, "REQUEST_SESSION_CHANGED"):
                self.request(op, **dict(request, ticket=self.ticket()))
        self.assertEqual(self.patrol.state["queue_state"], "HELD")
        self.assertEqual(len(self.request("state")["queue"]), 1)

    def test_old_ticket_cannot_cancel_new_job_or_target_missing_run(self):
        route = self.command("save", name="제자리", points=[dict(x=0, y=0)])
        self.command("approve", **route)
        self.command("enqueue", route_id=route["route_id"])
        second = self.command("enqueue", route_id=route["route_id"])
        self.command("arm")
        self.app.tick(.05)
        old = self.request("state")
        self.assertTrue(old["run_id"])
        for _ in range(8):
            self.app.tick(.05)
            if self.patrol.state["item"] == second["item_id"]:
                break
        current = self.request("state")
        self.assertEqual(current["item"], second["item_id"])
        self.assertNotEqual(old["run_id"], current["run_id"])
        run = current["run_id"]
        version = current["queue_version"]
        for params, error in [
            ({}, "RUN_ID_REQUIRED"),
            (dict(expected_queue_version=version), "RUN_ID_REQUIRED"),
            (dict(run_id=run), "QUEUE_VERSION_REQUIRED"),
            (dict(run_id=None, expected_queue_version=version), "RUN_ID_REQUIRED"),
            (dict(run_id=old["run_id"], expected_queue_version=version), "RUN_CHANGED"),
            (dict(run_id=run, expected_queue_version=old["queue_version"]), "QUEUE_VERSION"),
        ]:
            with self.subTest(params=params), self.assertRaisesRegex(ValueError, error):
                self.request("command", request_id="rejected-cancel", action="cancel",
                             ticket=old["session"]["ticket"], params=params)
            self.assertEqual(self.patrol.state["queue_version"], version)
            self.assertEqual(self.patrol.state["run_id"], run)
            self.assertEqual(self.patrol.state["queue_state"], "ARMED")
        self.command("cancel")
        self.assertEqual(self.patrol.state["phase"], "STOPPING")

    def test_queue_controls_reject_missing_context_before_side_effects(self):
        version = self.patrol.state["queue_version"]
        for action in ("arm", "pause", "resume", "return", "cancel"):
            with self.subTest(action=action), self.assertRaisesRegex(ValueError, "RUN_ID_REQUIRED"):
                self.request("command", request_id="missing-run", action=action,
                             params=dict(expected_queue_version=version), ticket=self.ticket())
        for action in ("arm", "pause", "resume", "return", "cancel", "enqueue", "schedule",
                       "unschedule", "save", "delete", "reorder"):
            params = {"route_id": 1} if action in ("save", "delete", "enqueue", "schedule") else {}
            if action in ("arm", "pause", "resume", "return", "cancel"):
                params["run_id"] = "job"
            with self.subTest(action=action), self.assertRaisesRegex(ValueError, "QUEUE_VERSION_REQUIRED"):
                self.request("command", request_id="missing-version", action=action,
                             params=params, ticket=self.ticket())
        self.assertEqual(self.patrol.state["queue_version"], version)
        self.request("command", request_id="priority-stop", action="stop")
        self.assertEqual(self.patrol.state["reason"], "STOP")

    def test_mock_estop_needs_dedicated_reset_and_operator_resume(self):
        self.command("enqueue", route_id=1)
        self.command("arm")
        self.app.tick(.05)
        for kind in ("estop", "station_unavailable", "clear"):
            self.request("inject", request_id="stimulus-" + kind, action=kind, ticket=self.ticket())
            self.app.tick(.7)
            self.assertTrue(self.request("state")["robot"]["estop_latched"])
            with self.assertRaisesRegex(ValueError, "WAIT_FOR_SAFE_STOP"):
                self.command("resume")
            self.assertFalse(any(self.sim.command))
        self.request("inject", request_id="separate-reset", action="reset_estop", ticket=self.ticket())
        self.assertFalse(self.request("state")["robot"]["estop_latched"])
        self.assertEqual(self.patrol.state["queue_state"], "HELD")
        self.command("resume")
        self.app.tick(.05)
        self.assertGreater(self.sim.speed, 0.)

    def test_manual_release_gap_and_late_press(self):
        with self.assertRaises(ValueError):
            self.move(1)
        self.move(2, False)
        old = self.ticket()
        self.move(3, ticket=old)
        self.app.tick(.05)
        self.assertGreater(self.sim.speed, 0.)
        self.now += .2
        self.app.tick(.05)
        self.assertEqual(self.sim.speed, 0.)
        with self.assertRaises(ValueError):
            self.move(4)
        self.move(5, False)
        with self.assertRaises(ValueError):
            self.move(6, ticket=old)
        self.move(9, False)
        with self.assertRaises(ValueError):
            self.move(8)
        with self.assertRaises(ValueError):
            self.move(10, vx=1.01)
        self.assertIsNone(self.sim.manual)

    def test_auto_and_fault_block_manual_motion(self):
        self.command("arm")
        self.move(1, False)
        with self.assertRaises(ValueError):
            self.move(2)
        self.command("pause")
        self.request("inject", request_id="fault-001", action="stale", ticket=self.ticket())
        self.move(3, False)
        with self.assertRaises(ValueError):
            self.move(4)
        self.assertFalse(self.request("state")["robot"]["camera_fresh"])

    def test_w_uses_keypad_speed_and_conflicting_keys_withdraw_manual_control(self):
        def sample(seq, keys, vx=.45):
            return self.request("teleop", seq=seq, ticket=self.ticket(), keys=keys,
                                vx=vx, vy=0., wz=0., pressed=True)

        with self.assertRaises(ValueError):
            sample(1, "W")
        self.move(2, False)
        sample(3, "KeyW")
        self.app.tick(.05)
        self.assertEqual(self.sim.command, (.45, 0., 0.))
        with self.assertRaises(ValueError):
            sample(4, ["W", "S"])
        self.app.tick(.05)
        self.assertEqual(self.sim.command, (0., 0., 0.))
        with self.assertRaises(ValueError):
            sample(5, "W")
        self.app.tick(.5)
        self.move(6, False)
        with self.assertRaises(ValueError):
            sample(7, "ArrowUp", vx=-.35)
        self.assertIsNone(self.sim.manual)

    def test_delayed_manual_packets_keep_their_original_deadline(self):
        self.move(1, False)
        ticket = self.ticket()
        self.now += .16
        self.move(2, ticket=ticket)
        self.app.tick(.05)
        self.assertGreater(self.sim.speed, 0.)
        self.now += .05
        self.app.tick(.05)
        self.assertEqual(self.sim.speed, 0.)
        with self.assertRaises(ValueError):
            self.move(3)

    def test_mismatched_authorization_and_stale_run_are_rejected(self):
        route = self.command("save", name="검토", points=self.patrol.map.demo_points()[0])
        with self.assertRaisesRegex(ValueError, "APPROVAL_TOKEN"):
            self.command("approve", route_id=route["route_id"], token="wrong")
        self.command("approve", **route)
        self.command("enqueue", route_id=route["route_id"])
        self.command("arm")
        self.app.tick(.05)
        run = self.patrol.state["run_id"]
        self.assertTrue(run)
        self.command("pause", run_id=run)
        for op in ("cancel", "resume", "return"):
            with self.assertRaisesRegex(ValueError, "RUN_CHANGED"):
                self.command(op, run_id="outdated")
            self.assertEqual(self.patrol.state["run_id"], run)
            self.assertEqual(self.patrol.state["phase"], "HELD")

    def test_delayed_stop_retry_does_not_end_a_new_session_or_duplicate_history(self):
        stop = dict(request_id="same-stop-01", action="stop")
        self.request("command", **stop)
        self.command("arm")
        self.request("command", **stop)
        self.assertEqual(self.patrol.state["queue_state"], "ARMED")
        self.request("command", request_id="fresh-stop-02", action="stop")
        self.assertEqual(self.patrol.state["queue_state"], "HELD")
        events = [e for e in self.patrol.events() if e["detail"].get("request_id") == "same-stop-01"]
        self.assertEqual(len(events), 1)

    def test_schedule_and_cancellation_are_scoped_to_the_selected_item(self):
        future = self.command("enqueue", route_id=2, scheduled_at=self.sim.now + 3600)
        current = self.command("enqueue", route_id=1)
        self.command("arm")
        self.app.tick(.05)
        self.assertEqual(self.patrol.state["item"], current["item_id"])
        self.command("cancel", **future)
        self.assertEqual(self.patrol.state["queue_state"], "ARMED")
        self.assertEqual([q["id"] for q in self.request("state")["queue"]], [current["item_id"]])

    def test_no_arbitrary_control_and_no_bad_sql_parameters(self):
        for action, params in (("cmd_vel", {}), ("enqueue", {"route_id": []}), ("reset", {}),
                               ("ack", {"event_id": 1, "operator": "위임"}), ("save", {"points": False})):
            with self.assertRaises(ValueError):
                self.command(action, **params)
        self.assertFalse(self.patrol.storage_fault)
        with self.assertRaises(ValueError):
            self.request("inject", request_id="no-real-01", action="REAL", ticket=self.ticket())

    def test_charge_inspection_ack_replay_and_report(self):
        self.request("inject", request_id="low-power", action="low_battery", ticket=self.ticket())
        self.request("inject", request_id="incident-01", action="incident", ticket=self.ticket())
        self.command("enqueue", route_id=1)
        self.command("arm")
        for _ in range(480):
            self.app.tick(.05)
            if not self.patrol.state["run_id"]:
                break
        state = self.request("state")
        run = state["runs"][0]
        self.assertEqual(run["status"], "SUCCEEDED")
        event = next(e for e in state["events"] if e["kind"] == "INCIDENT")
        self.command("ack", event_id=event["id"], note="인계")
        report = self.app.handle("report", body=run["id"])
        self.assertEqual(len(report["charges"]), 1)
        self.assertFalse(report["missed"])
        self.assertGreater(len(report["trajectory"]), 10)
        self.assertEqual(report["visits"][0]["result"], "INCIDENT")
        stored = next(e for e in report["events"] if e["id"] == event["id"])
        self.assertEqual(stored["ack_by"], "점검자")
        self.assertEqual(stored["note"], "인계")
        self.assertEqual(self.app.handle("events", body=event["id"]-1)[0], stored)
