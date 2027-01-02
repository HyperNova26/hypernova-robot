# SPDX-License-Identifier: Apache-2.0
"""Prepare an immutable v3 input set, then admit the live Nav2 costmap in one ROS graph."""
from dataclasses import dataclass
import hashlib
from pathlib import Path
import time

from hn_patrol.campus_guard import CampusGuard
from hn_patrol.route import CampusMap

SOURCE = "77df714da26eda9bf76519429f5cbb366cf5b471"
TOPIC = "/global_costmap/costmap"
# Team v3 archive and the extra 5 cm height exclusion from mesh_v3, respectively.
# Do not rely on a folder name or a source marker to admit a different bundle.
HASHES = {
    "map.yaml": "fca163d7fea2e0aa6947acd6712f82d160abe8beaf4e58232c7869e9ce410a3b",
    "map.png": "b96bbabbec1d3471e18e46b5336510b6c0a1fd3fec257c1c4aa7fc8729548d6d",
    "keepout_mask.yaml": "55f91ceab092974c1e36d750f52d485035167c8785490439150b869e8801f8d7",
    "keepout_mask.png": "e710d2c11dd0d135985df7dcd5dd1a6aef77f3905d44c57d2bd39c28ba0c385d",
    "sim_nogo.pgm": "03d42665fe3630497322e0e904252f2deb3503c7d898a7822d49d826b879e716",
}


@dataclass(frozen=True)
class CampusInputs:
    campus: CampusMap
    directory: Path
    freeze: Path | None = None  # Only the automated trial can suspend its subscription.

    @classmethod
    def prepare(cls, directory, terrain, work, *, fault_trial=False):
        directory, terrain = Path(directory).expanduser(), Path(terrain).expanduser()
        marker = directory / "SOURCE_COMMIT"
        if marker.exists() and marker.read_text().strip() != SOURCE:
            raise ValueError("CAMPUS_SOURCE_MISMATCH")
        snapshot = work / "campus_v3"
        snapshot.mkdir()
        for name, expected in HASHES.items():
            src = (terrain.parent if name == "sim_nogo.pgm" else directory) / name
            data = src.read_bytes()
            if hashlib.sha256(data).hexdigest() != expected:
                raise ValueError(f"CAMPUS_FILE_MISMATCH: {name}")
            (snapshot / name).write_bytes(data)
        # The comment in the terrain YAML can vary by ground-grid filename.
        # CampusMap checks its actual metadata and requires an aligned PGM.
        (snapshot / "sim_nogo.yaml").write_bytes(terrain.read_bytes())
        (snapshot / "SOURCE_COMMIT").write_text(SOURCE + "\n")
        campus = CampusMap.load(snapshot, sim_nogo_yaml=snapshot / "sim_nogo.yaml")
        # Pre-compute the image and example routes before the 50 Hz graph starts.
        campus.png()
        for points in campus.demo_points():
            campus.route(points)
        return cls(campus, snapshot, work / "freeze_costmap" if fault_trial else None)


class CampusMonitor:
    def __init__(self, world, inputs):
        from nav_msgs.msg import OccupancyGrid
        self.world, self.inputs = world, inputs
        self.guard = CampusGuard(inputs.campus)
        self.proof = {}
        self.received = 0
        self.last_received_stamp_ns = 0
        world.node.create_subscription(OccupancyGrid, TOPIC, self.receive, 1)

    def _writers(self):
        return self.world.node.get_publishers_info_by_topic(TOPIC)

    def receive(self, msg):
        received_ms = time.monotonic_ns() // 1_000_000
        sim_ns = self.world.steps * 20_000_000
        if self.inputs.freeze and self.inputs.freeze.exists():
            return
        inbox = getattr(self.world, "inbox", None)
        if inbox is not None:
            sample = self.guard.prepare(msg, self._writers(), sim_ns=sim_ns, received_ms=received_ms)
            inbox.put(self._apply, sample)
            return
        was = self.guard.reason
        accepted = self.guard.receive(msg, self._writers(), sim_ns=sim_ns)
        self._record(msg, was, accepted)

    def _apply(self, sample):
        was = self.guard.reason
        accepted = self.guard.apply(sample, sim_ns=self.world.steps * 20_000_000)
        self._record(sample.grid, was, accepted)

    def _record(self, msg, was, accepted):
        # Raw delivery is separate from an accepted grid. In particular, a
        # late update cannot reset a previously latched costmap fault.
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        sec, ns = getattr(stamp, "sec", None), getattr(stamp, "nanosec", None)
        self.last_received_stamp_ns = sec * 1_000_000_000 + ns if type(sec) is type(ns) is int else 0
        if accepted:
            self.received += 1
            self.proof = dict(self.guard.evidence, source_commit=SOURCE,
                              terrain_sha256=HASHES["sim_nogo.pgm"])
        if was != self.guard.reason:
            print("Campus costmap:", self.guard.reason, flush=True)

    def status(self):
        ok = self.guard.ready(self._writers(), sim_ns=self.world.steps * 20_000_000)
        reason = self.guard.reason
        if ok:
            fault = self.guard.position_fault(self.world.x, self.world.y)
            reason, ok = fault or reason, not fault
        status = dict(self.proof, ready=ok, reason=reason, age_ms=self.guard.age_ms,
                      received=self.received, latched=self.guard.latched)
        if self.guard.first_block:
            status["first_block"] = dict(self.guard.first_block)
        return status
