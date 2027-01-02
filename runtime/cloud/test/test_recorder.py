# SPDX-License-Identifier: Apache-2.0
"""Accelerated MOCK with the actual patrol event log, camera worker, FFmpeg and outbox."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

CLOUD = Path(__file__).resolve().parents[1]
PKGS = CLOUD.parents[1] / "ros_pkgs"
sys.path[:0] = [str(CLOUD), str(PKGS / "hn_gateway"), str(PKGS / "hn_patrol")]
from hn_gateway.gateway import Gateway
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator
from archive import Archive
from recorder import Recorder


class Clips(unittest.TestCase):
    def setUp(self):
        if not all(shutil.which(exe) for exe in ("ffmpeg", "ffprobe")):
            self.skipTest("Install FFmpeg with VP8 support for MOCK recording")
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        patrol = Patrol(self.root / "cloud-mock.sqlite3", CampusMap.synthetic(), mode="MOCK")
        self.addCleanup(patrol.close)
        sim = Simulator(patrol)
        sim.seed_demo()
        self.gateway = Gateway(patrol, sim, clock=lambda: 0.)
        self.gateway.handle("claim", body={"operator": "test"})

    def camera(self, window=400):
        rec = Recorder(self.root, self.gateway, window_ms=window)
        self.addCleanup(rec.close)
        return rec

    def tick(self, recorder, count):
        for _ in range(count):
            self.gateway.tick(.05)
            recorder.sample()

    def test_real_patrol_incident_and_decodable_window(self):
        rec = self.camera(5000)
        self.tick(rec, 42)
        p = self.gateway.patrol
        p.command("test-enqueue", "enqueue", route_id=1)
        p.command("test-start", "arm", run_id=None)
        self.gateway.sim.inject("incident")
        self.tick(rec, 170)
        rec.close()
        (meta, path), = rec.pending()
        event, = [e for e in p.events() if e["kind"] == "INCIDENT"]
        self.assertTrue(event["run_id"])
        self.assertEqual((meta["event_id"], meta["run_id"], meta["at"]),
                         (event["id"], event["run_id"], event["at"]))
        self.assertEqual((meta["before_ms"], meta["after_ms"], meta["complete"]), (5000, 5000, True))
        self.assertEqual(meta["sha256"], hashlib.sha256(path.read_bytes()).hexdigest())
        info = subprocess.check_output(["ffprobe", "-v", "error", "-count_frames", "-show_streams",
                                       "-of", "json", path])
        stream, = json.loads(info)["streams"]
        self.assertEqual((stream["codec_name"], stream["nb_read_frames"], stream["r_frame_rate"]),
                         ("vp8", "51", "5/1"))

    def test_overlap_missing_sample_and_short_startup(self):
        rec = self.camera()
        self.tick(rec, 2)
        self.gateway.sim.inject("estop")
        self.tick(rec, 8)
        with self.gateway.patrol.transaction():
            self.gateway.patrol.event("ALERT")
        self.gateway.tick(.05)
        for _ in range(3):
            self.gateway.tick(.05)  # camera unavailable at T + 200 ms
        self.tick(rec, 12)
        rec.close()
        (first, _), (second, _) = rec.pending()
        self.assertEqual((first["kind"], first["before_ms"], first["complete"]),
                         ("MOCK_ESTOP_LATCHED", 0, False))
        self.assertEqual((second["kind"], second["before_ms"], second["after_ms"], second["complete"]),
                         ("ALERT", 400, 400, False))
        self.assertNotEqual(first["id"], second["id"])

    def test_restart_no_recreation_ack_and_corrupt_clip(self):
        rec = self.camera()
        self.tick(rec, 10)
        self.gateway.sim.inject("estop")
        self.tick(rec, 3)
        rec.close()
        (meta, path), = rec.pending()
        self.assertFalse(meta["complete"])
        self.assertEqual(meta["after_ms"], 0)
        self.gateway.patrol.close()
        patrol = Patrol(self.root / "cloud-mock.sqlite3", CampusMap.synthetic(), mode="MOCK")
        self.addCleanup(patrol.close)
        self.gateway = Gateway(patrol, Simulator(patrol), clock=lambda: 0.)
        restored = self.camera()
        self.tick(restored, 12)
        restored.close()
        self.assertEqual(rec.store_id, restored.store_id)
        self.assertEqual(restored.pending(), [(meta, path)])
        marker = path.with_suffix(".json")
        marker.write_text(json.dumps({k: v for k, v in meta.items() if k != "at"}))
        with self.assertLogs("recorder", level="WARNING"):
            self.assertEqual(restored.pending(), [])
        marker.write_text(json.dumps(meta))
        path.write_bytes(b"bad")
        with self.assertLogs("recorder", level="WARNING"):
            self.assertEqual(restored.pending(), [])
        with self.assertRaises(ValueError):
            restored.ack("../invalid")
        restored.ack(meta["id"])
        self.assertFalse(path.exists())
        self.assertEqual(list(restored.root.iterdir()), [])

    def test_encoder_failure_cannot_publish_or_change_control(self):
        rec = self.camera()
        self.tick(rec, 10)
        with patch("recorder.subprocess.run", side_effect=OSError("Encoder unavailable")):
            with self.assertLogs("recorder", level="ERROR"):
                self.gateway.sim.inject("estop")
                self.tick(rec, 12)
                rec.close()
        self.assertTrue(self.gateway.patrol.state["mock_estop_latched"])
        self.assertEqual(rec.pending(), [])
        self.assertEqual(list(rec.root.iterdir()), [])

    def test_full_archive_preserves_pending_clip_and_duplicate_is_idempotent(self):
        rec = self.camera()
        self.tick(rec, 12)
        self.gateway.sim.inject("estop")
        rec.sample()  # Command between ticks, same MOCK timestamp.
        self.tick(rec, 10)
        rec.close()
        (meta, path), = rec.pending()
        self.assertTrue(meta["complete"])
        archive = Archive(self.root / "archive.sqlite3", capacity=meta["size"] - 1)
        with self.assertRaises(BufferError):
            archive.save(meta, path.read_bytes())
        self.assertEqual(archive.list(), [])
        self.assertEqual(rec.pending(), [(meta, path)])
        archive.capacity += 1
        archive.save(meta, path.read_bytes())
        archive.save(meta, path.read_bytes())
        self.assertEqual(archive.list(), [meta])
        self.assertEqual(archive.video(meta["id"]), path.read_bytes())


if __name__ == "__main__":
    unittest.main(verbosity=2)
