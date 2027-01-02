# SPDX-License-Identifier: Apache-2.0
"""Real loopback sockets with a stationary stand-in for the Nav2 gateway."""
import base64
import hashlib
from pathlib import Path
import sys
import threading
import time

CLOUD = Path(__file__).resolve().parents[1]
PKGS = CLOUD.parents[1] / "ros_pkgs"
sys.path[:0] = [str(CLOUD / "sim"), str(PKGS / "hn_gateway"), str(PKGS / "hn_patrol")]

from wss_fixture import CloudFixture, HERE, aiohttp, credentials
from hn_gateway.gateway import Gateway
from hn_gateway.server import Server
from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap


class Stationary(Gateway):
    mode = "SIM"
    pixels = bytes((177, 31, 21)) * (160 * 78)

    def _connection(self, connected):
        self.patrol.tick(Observation(*self.patrol.map.station, connected=connected))

    def _zero(self):
        self.motion = 0

    def tick(self, dt):
        self._expire(self.clock())
        self._connection(bool(self.token))

    def snapshot(self):
        state = self.patrol.snapshot()
        step = int(time.monotonic() * 25)
        state.update(robot=vars(self.patrol.obs), nav2=dict(system_sim=True, drawn_routes=True,
                     physics=dict(simulation_only=True, feedback_axes=12)),
                     camera=dict(step=step, fresh=True, age_ms=0, lifetime_ms=250, width=160, height=78,
                                 rgb=base64.b64encode(self.pixels).decode(), sha256=hashlib.sha256(self.pixels).hexdigest()))
        return state


def stationary_gateway(self, db=":memory:"):
    campus = CampusMap.synthetic()
    patrol = Patrol(db, campus, mode="SIM", web_nav2=True)
    self.addCleanup(patrol.close)
    grid = dict(campus.metadata(), sim_nogo=True)  # Contract only, no campus assets.
    campus.metadata = lambda: grid
    self.local = Stationary(patrol, None)
    self.gateway_server = server = Server(self.local, campus, 0, synthetic=False)
    stop = threading.Event()
    worker = threading.Thread(target=server.run, args=(stop,), daemon=True)
    worker.start()
    self.addCleanup(worker.join, 3)
    self.addCleanup(stop.set)
    return server.server_port
