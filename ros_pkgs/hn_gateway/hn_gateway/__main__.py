# SPDX-License-Identifier: Apache-2.0
"""Run the local M5 MOCK web console. No ROS or hardware transport."""
import argparse
from pathlib import Path
import signal
import threading

from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator

from .gateway import Gateway
from .server import Server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", default=":memory:", help="SQLite path, default is a temporary in-memory database")
    parser.add_argument("--map", type=Path, help="v3 nav2 directory, default is a synthetic test grid")
    parser.add_argument("--port", type=int, default=8795)
    parser.add_argument("--speed", type=int, choices=range(1, 9), default=1)
    parser.add_argument("--demo", action="store_true", help="seed two routes on a new database only")
    args = parser.parse_args()
    if not 0 <= args.port <= 65535:
        parser.error("invalid port")
    seed = args.demo and (args.db == ":memory:" or not Path(args.db).exists())
    campus = CampusMap.load(args.map) if args.map else CampusMap.synthetic()
    patrol = Patrol(args.db, campus, mode="MOCK")
    try:
        sim = Simulator(patrol)
        if seed:
            sim.seed_demo()
        app = Gateway(patrol, sim, speed=args.speed)
        server = Server(app, campus, args.port, synthetic=not args.map)
        stopped = threading.Event()
        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, lambda *_: stopped.set())
        print(f"HYPER MOCK · http://127.0.0.1:{server.server_port}/", flush=True)
        server.run(stopped)
    finally:
        patrol.close()


if __name__ == "__main__":
    main()
