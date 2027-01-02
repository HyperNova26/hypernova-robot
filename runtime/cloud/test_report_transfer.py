# SPDX-License-Identifier: Apache-2.0
"""One file-backed, stationary SIM behind the same loopback WSS operator link."""
import asyncio
import base64
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from test_link import CloudFixture
from test_sim_link import stationary_gateway
from hn_patrol.report_worker import ReportSource
from report_pages import PAGE_BYTES, ReportPages


class Reports(CloudFixture):
    mode = "SIM"

    async def asyncSetUp(self):
        database = tempfile.TemporaryDirectory(prefix="hn-history-")
        self.addCleanup(database.cleanup)
        self.database = Path(database.name)/"patrol.db"
        port = stationary_gateway(self, self.database)
        self.robot_options = ("--sim-port", str(port))
        p = self.local.patrol
        with p.transaction():
            p.write("INSERT INTO runs(id,name,status,provenance) VALUES('trip','도서관','HELD','{}')")
        await super().asyncSetUp()

    async def test_operator_and_observer_get_only_the_exact_run_and_cycle(self):
        from types import SimpleNamespace as Record
        from test_sim_link import PKGS
        with patch.object(sys, "path", [str(PKGS/"hn_patrol"/"test"), *sys.path]):
            from m36_blackbox import JointRecorder
        values = [i/100 for i in range(12)]
        drive = Record(world=Record(drives=Record(target=Record(tolist=lambda: values))),
                       report=dict(ok=True, valid=True, confirmed=7, applied=7, sample_ms=800,
                                   q=values, dq=values, tau=values), seq=7, now=820000, halt=False, fault="")
        with JointRecorder(self.database, "L3_SIM", list(map(str, range(12))),
                           decode=lambda report, seq, now: Record(**report)) as log:
            log.capture(40, 1., dict(run="trip", attempt=1, phase="NAV"), drive)
        _, observer = await self.reader("observer")
        summary = (await observer("report", "trip"))["blackbox"]
        self.assertEqual(summary["frames"], 1)
        self.assertEqual(summary["latest"]["axes"][-1]["position_rad"], .11)
        for read in (observer, self.rpc):
            reply = await read("report", "trip/joints/40")
            self.assertEqual(reply["frame"], summary["latest"])
            self.assertIsNone((await read("report", "trip/joints/39"))["frame"])
            for key in ("other/joints/40", "trip/joints/0", "trip/joints/41/extra", "trip/../state"):
                await read("report", key, status=400)

    async def test_large_snapshot_survives_live_changes_and_rejects_foreign_cursor(self):
        p = self.local.patrol

        def seed():
            with p.transaction():
                p.db.executemany("""INSERT INTO samples(run_id,at,attempt,goal_id,x,y,yaw,speed,soc,control,command)
                    VALUES('trip',?,1,?,1.23,4.56,0.111111,0.45,0.555555555,'AUTO','[0.45,0,0]')""",
                    ((i*.1, "goal-" + str(i).zfill(27)) for i in range(21000)))
        await asyncio.to_thread(seed)
        ref = await asyncio.to_thread(p.report, "trip")
        _, observer = await self.reader("observer")
        part = await observer("report", "trip")
        with p.transaction():
            p.write("UPDATE runs SET status='CANCELED' WHERE id='trip'")
        self.assertGreater(part["size"], 4 * 1024**2)
        key, size = part["snapshot"], part["size"]
        data = bytearray()
        while True:
            self.assertEqual((part["snapshot"], part["run_id"], part["offset"], part["size"]),
                             (key, "trip", len(data), size))
            chunk = base64.b64decode(part["report_part"], validate=True)
            self.assertEqual(len(chunk), min(size-len(data), PAGE_BYTES))
            data.extend(chunk)
            if len(data) == size:
                break
            cursor = dict(snapshot=key, run_id="trip", offset=len(data))
            if len(data) == PAGE_BYTES:
                await self.rpc("report_part", cursor, status=400)  # a different login
                await observer("report_part", dict(cursor, run_id="wrong"), status=400)
                await observer("report_part", dict(cursor, offset=0), status=400)
                await asyncio.sleep(.05)  # Slow browser before pulling the next frame.
                self.assertEqual((await self.rpc("state"))["mode"], "SIM")
            part = await observer("report_part", cursor)
        self.assertEqual(await asyncio.to_thread(json.loads, data), ref)
        await observer("report_part", cursor, status=400)

    async def test_waiting_report_never_holds_stop_or_heartbeat(self):
        state = await self.claim()
        _, observer = await self.reader("observer")
        entered, unblock = threading.Event(), threading.Event()
        original = ReportSource.render

        def delayed(source):
            entered.set()
            unblock.wait(3)
            return original(source)

        with patch.object(ReportSource, "render", delayed):
            history = asyncio.create_task(observer("report", "trip"))
            try:
                self.assertTrue(await asyncio.to_thread(entered.wait, 1))
                await self.rpc("heartbeat", dict(ticket=state["session"]["ticket"], seq=1))
                await self.rpc("command", dict(action="stop", request_id="during-history"))
                self.assertEqual((await self.rpc("state"))["reason"], "STOP")
                self.assertFalse(history.done())
            finally:
                unblock.set()
            self.assertEqual((await history)["run"]["id"], "trip")
        with patch.object(ReportSource, "render", side_effect=TimeoutError()):
            await self.rpc("report", "trip", status=503)
        self.assertTrue((await self.rpc("state"))["session"]["mine"])
        await self.rpc("report", "missing", status=400)

    async def test_revoke_discards_pending_read_without_resurrecting_grant(self):
        await self.claim()
        _, supervisor = await self.reader("supervisor")
        grant = (await supervisor("state"))["session"]["grant"]
        entered, unblock = threading.Event(), threading.Event()
        original = ReportSource.render

        def delayed(source):
            entered.set()
            unblock.wait(3)
            return original(source)

        with patch.object(ReportSource, "render", delayed):
            self.seq += 1
            await self.ws.send_json(dict(type="rpc", id=self.seq, op="report", token=self.token, body="trip"))
            try:
                self.assertTrue(await asyncio.to_thread(entered.wait, 1))
                await supervisor("revoke", {"grant": grant})
                self.assertIsNone(self.local.token)
            finally:
                unblock.set()
        self.assertIsNone((await supervisor("state"))["session"]["owner"])


class Cursor(unittest.TestCase):
    def test_disconnect_and_inactivity_forget_snapshots(self):
        pages = ReportPages()
        pages.begin("logged-in", "trip", b"x"*(PAGE_BYTES+1))
        pages.expire({"different"})
        self.assertFalse(pages.active)
        pages.begin("logged-in", "trip", b"x"*(PAGE_BYTES+1))
        with patch("report_pages.time.monotonic", return_value=time.monotonic()+120):
            pages.expire({"logged-in"})
        self.assertFalse(pages.active)
