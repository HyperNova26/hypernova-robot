# SPDX-License-Identifier: Apache-2.0
"""Event-scoped simulation video. A camera worker captures the forward view, map and pose.
A separate encoder consumes bounded clips. Neither worker touches the motion API.
"""
import base64
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import hashlib
import io
import json
import logging
import math
from pathlib import Path
from queue import Full, Queue
import re
import secrets
import sqlite3
import subprocess
from threading import BoundedSemaphore, Thread
import zlib

from PIL import Image, ImageDraw, ImageFont

from common import MAX_CLIP, validate_clip
from hn_patrol import mock_camera


FPS = 5
STEP = 1000 // FPS
SIZE = (480, 270)
TRIGGERS = {"INCIDENT", "UNKNOWN", "ANOMALY", "ALERT", "MOCK_ESTOP_LATCHED"}
# The latch and the failed inspection already have their own events.
SKIP_HOLDS = {"PAUSED", "CANCELED", "RESTART", "ESTOP", "INSPECTION_UNKNOWN"}
LOG = logging.getLogger(__name__)


@dataclass(frozen=True)
class Sample:
    ms: int
    x: float
    y: float
    yaw: float
    speed: float
    state: str
    rgb: bytes | None = None


class Recorder:
    """Capture up to 20 Hz on the MOCK clock. Publish 5 Hz clips with an exact event offset."""

    source = "MOCK"
    tolerance_ms = 25

    def __init__(self, data_dir, gateway, *, window_ms=5000):
        if (gateway.mode != "MOCK" or gateway.period != .05 or type(window_ms) is not int
                or not 0 < window_ms <= 5000 or window_ms % STEP):
            raise ValueError("Expected a 20 Hz MOCK and a 200–5000 ms window in 200 ms steps")
        self.gateway, self.window = gateway, window_ms
        p = gateway.patrol
        # Store identity survives process restarts but changes on DB replacement.
        p.write("CREATE TABLE IF NOT EXISTS clip_origin(id INTEGER PRIMARY KEY, store_id TEXT NOT NULL)")
        p.write("INSERT OR IGNORE INTO clip_origin VALUES(1,?)", secrets.token_hex(16))
        self.store_id = p.one("SELECT store_id FROM clip_origin WHERE id=1")["store_id"]
        self.cursor = p.one("SELECT COALESCE(MAX(id),0) AS n FROM events")["n"]
        self.epoch = gateway.sim.now
        self.map = p.map.metadata()
        self.station = p.map.station
        self._start(Path(data_dir) / "clip-outbox", p.map.png())

    def _start(self, root, png):
        self.root = root
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        with Image.open(io.BytesIO(png)) as image:
            self.scene = image.convert("RGB").resize((132, 100), Image.Resampling.NEAREST)
        try:
            self.font = ImageFont.truetype("DejaVuSans.ttf", 14)
        except OSError:
            self.font = ImageFont.load_default()
        self.inbox = Queue(maxsize=256)
        self.capacity = BoundedSemaphore(4)
        self.encoder = ThreadPoolExecutor(1, "clip-encoder")
        self.camera = Thread(target=self._capture, name="clip-camera", daemon=True)
        self.camera.start()

    def sample(self):
        """Called just after a gateway tick. Never wait for a worker or serialize video here."""
        sim = self.gateway.sim
        p = sim.patrol
        try:
            # Keep large route snapshots and command payloads out of the camera queue.
            events = p.rows("""SELECT id, at, kind, run_id, CASE WHEN kind='HELD' THEN detail END AS hold
                               FROM events WHERE id>? ORDER BY id LIMIT 32""", self.cursor)
            fault = "ESTOP" if p.state.get("mock_estop_latched") else sim.fault.upper()
            frame = Sample(round((sim.now - self.epoch) * 1000), sim.x, sim.y, sim.yaw, sim.speed,
                           fault or p.state["phase"])
            self.inbox.put_nowait((frame, events))
            if events:
                self.cursor = events[-1]["id"]
        except (Full, sqlite3.Error):
            LOG.warning("Camera sample dropped; previous samples will not be replayed")

    def close(self):
        if self.camera.is_alive():
            self.inbox.put(None)
            self.camera.join()
        self.encoder.shutdown(wait=True)

    def _image(self, f):
        # The M33 optical fixture is independent of the navigation grid.
        rgb = mock_camera.render((f.x, f.y, f.yaw), self.station) if self.source == "MOCK" else f.rgb
        view = Image.frombytes("RGB", (mock_camera.WIDTH, mock_camera.HEIGHT), rgb)
        im = Image.new("RGB", SIZE, "#0c192c")
        im.paste(view.resize((320, 156), Image.Resampling.NEAREST), (8, 39))
        im.paste(self.scene, (340, 39))
        d = ImageDraw.Draw(im)
        grid = self.map
        x = 340 + (f.x - grid["origin"][0]) / grid["resolution"] * 132 / grid["width"]
        y = 39 + (grid["height"] - (f.y - grid["origin"][1]) / grid["resolution"]) * 100 / grid["height"]
        d.ellipse((x-5, y-5, x+5, y+5), "#116e70", "#ffffff", 1)
        d.line((x, y, x+9*math.cos(f.yaw), y-9*math.sin(f.yaw)), "#e45235", 2)
        d.text((8, 10), self.source + "   /   TEST LANE", "#83d7d3", self.font)
        d.text((340, 10), "PATROL MAP", "#83d7d3", self.font)
        d.text((340, 147), f"X  {f.x:+.2f} m", "white", self.font)
        d.text((340, 173), f"Y  {f.y:+.2f} m", "white", self.font)
        d.text((340, 202), f"{f.speed:.2f} m/s", "white", self.font)
        d.text((8, 202), f.state, "#ffbc75" if f.state == "ESTOP" else "white", self.font)
        d.text((188, 202), f"Yaw  {math.degrees(f.yaw):.0f} deg", "white", self.font)
        return zlib.compress(im.tobytes(), level=1)

    def _capture(self):
        # Share the same camera frames between overlapping events. Keep both
        # sides of the longest window, and at most eight pending event markers.
        ring = deque(maxlen=2 * self.window // 50 + 2)
        active = []
        while True:
            job = self.inbox.get()
            if job is None:
                for at, event in active:
                    self._submit(at, event, ring)
                return
            frame, events = job
            try:
                # Commands can update a simulated observation without advancing
                # the clock. Only its latest state belongs at that timestamp.
                if ring and ring[-1][0] == frame.ms:
                    ring.pop()
                if frame.state != "STALE":
                    ring.append((frame.ms, self._image(frame)))
                for event in events:
                    if (event["kind"] in TRIGGERS or
                            event["kind"] == "HELD" and json.loads(event["hold"]).get("reason") not in SKIP_HOLDS):
                        if len(active) >= 8:
                            LOG.warning("Capture queue full for event %s", event["id"])
                            continue
                        active.append((round((event["at"] - self.epoch) * 1000), event))
                while active and frame.ms >= active[0][0] + self.window:
                    at, event = active.pop(0)
                    self._submit(at, event, ring)
            except Exception:
                LOG.exception("Camera failed to capture sample")

    def _submit(self, at, event, ring):
        # Select actual captures only. Missing interior samples get a visible
        # gap, never a repeat of an earlier pose. Do not pad a short startup.
        slots = {}
        for stamp, image in ring:
            delta = stamp - at
            slot = round(delta / STEP)
            if abs(delta - slot * STEP) <= self.tolerance_ms and abs(slot * STEP) <= self.window:
                slots[slot] = image
        if not slots or not self.capacity.acquire(blocking=False):
            LOG.warning("No frames or encoder queue full for event %s", event["id"])
            return
        self.encoder.submit(self._save, event, slots)

    def _save(self, event, slots):
        ident = secrets.token_hex(16)
        temp = self.root / (ident + ".part")
        video = self.root / (ident + ".webm")
        manifest = self.root / (ident + ".json")
        try:
            if sum(1 for _ in self.root.glob("*.json")) >= 64:
                raise OSError("Unsent clip limit reached")
            start, end = min(0, min(slots)), max(0, max(slots))
            frames = end - start + 1
            pixels = bytearray()
            for index in range(start, end+1):
                im = (Image.frombytes("RGB", SIZE, zlib.decompress(slots[index])) if index in slots
                      else Image.new("RGB", SIZE, "#14243b"))
                draw = ImageDraw.Draw(im)
                if index not in slots:
                    draw.text((170, 112), "NO CAMERA SAMPLE", "#ffc899", self.font)
                draw.text((12, 232), f"#{event['id']}   {event['kind']}", "#ffbc75", self.font)
                draw.text((228, 10), f"T {index/FPS:+.1f} s", "#ffbc75", self.font)
                pixels.extend(im.tobytes())
            subprocess.run(["ffmpeg", "-nostdin", "-loglevel", "error", "-f", "rawvideo",
                            "-pix_fmt", "rgb24", "-s", "480x270", "-r", str(FPS), "-i", "pipe:0",
                            "-an", "-c:v", "libvpx", "-threads", "1", "-deadline", "realtime",
                            "-cpu-used", "8", "-pix_fmt", "yuv420p", "-f", "webm", str(temp)],
                           input=pixels, timeout=20, check=True)
            if not 0 < temp.stat().st_size <= MAX_CLIP:
                raise ValueError("Invalid clip size")
            meta = dict(id=ident, event_id=event["id"], store_id=self.store_id, kind=event["kind"],
                        at=event["at"], run_id=event["run_id"], before_ms=-start * STEP, after_ms=end * STEP,
                        complete=len(slots) == self.window * 2 // STEP + 1, window_ms=self.window,
                        frames=frames, fps=FPS, source=self.source, size=temp.stat().st_size,
                        sha256=hashlib.sha256(temp.read_bytes()).hexdigest())
            temp.replace(video)
            temp.write_text(json.dumps(meta, allow_nan=False), encoding="ascii")
            temp.replace(manifest)  # The manifest is the durable ready marker.
        except Exception:
            LOG.exception("Failed to encode event %s", event["id"])
            video.unlink(missing_ok=True)
        finally:
            self.capacity.release()
            temp.unlink(missing_ok=True)

    def pending(self):
        """Outbox entries survive disconnection and process restart until an authenticated ACK."""
        result = []
        for marker in self.root.glob("*.json"):
            try:
                video = marker.with_suffix(".webm")
                if (marker.is_symlink() or video.is_symlink() or not re.fullmatch("[a-f0-9]{32}", marker.stem)
                        or marker.stat().st_size > 4096 or not 0 < video.stat().st_size <= MAX_CLIP):
                    raise ValueError("Invalid outbox entry")
                meta = json.loads(marker.read_text(encoding="ascii"))
                validate_clip(meta, video.read_bytes())
                if meta["id"] != marker.stem or meta["source"] != self.source:
                    raise ValueError("Mismatched clip id")
                result.append((meta, video))
            except (KeyError, TypeError, ValueError, OSError, RecursionError):
                LOG.warning("Ignoring incomplete or corrupt clip %s", marker.name)
        return sorted(result, key=lambda pair: pair[0]["at"])

    def ack(self, ident):
        if not re.fullmatch("[a-f0-9]{32}", ident):
            raise ValueError("Invalid clip id")
        (self.root / (ident + ".json")).unlink(missing_ok=True)
        (self.root / (ident + ".webm")).unlink(missing_ok=True)


class SimRecorder(Recorder):
    """Read only the frames exported by the SIM. Never synthesize missing camera input."""

    source = "SIM"
    tolerance_ms = STEP // 2 - 1

    def __init__(self, data_dir, grid, png, state):
        self.window = 5000
        self.map = grid
        # SIM event numbers are scoped to one running Gateway. A WSS reconnect
        # or adapter restart retains that identity, a new simulation does not.
        self.store_id = hashlib.sha256(("SIM/" + state["event_stream"]).encode()).hexdigest()[:32]
        self.epoch = state["now"]
        self.cursor = max((e["id"] for e in state["events"]), default=0)
        self.last_step = -1
        self._start(Path(data_dir) / "sim-clip-outbox", png)

    def sample(self, state):
        robot, camera = state["robot"], state.get("camera")
        events = [dict(e, hold=json.dumps(e["detail"]) if e["kind"] == "HELD" else None)
                  for e in state["events"] if e["id"] > self.cursor]
        ms = round((state["now"] - self.epoch) * 1000)
        raw = None
        if (camera and camera.get("fresh") is True and camera["step"] > self.last_step
                and 0 <= camera["age_ms"] < camera["lifetime_ms"] <= 250
                and (camera["width"], camera["height"]) == (mock_camera.WIDTH, mock_camera.HEIGHT)):
            try:
                image = base64.b64decode(camera["rgb"], validate=True)
                if (len(image) == 3 * mock_camera.WIDTH * mock_camera.HEIGHT
                        and hashlib.sha256(image).hexdigest() == camera["sha256"]):
                    raw = image
                    ms -= camera["age_ms"]
                    self.last_step = camera["step"]
            except (TypeError, ValueError):
                pass  # An invalid exposure is a visible gap.
        frame = Sample(ms, robot["x"], robot["y"], robot["yaw"], robot["speed"],
                       state["phase"] if raw else "STALE", raw)
        try:
            self.inbox.put_nowait((frame, events))
            if events:
                self.cursor = events[-1]["id"]
        except Full:
            LOG.warning("SIM camera sample dropped")
