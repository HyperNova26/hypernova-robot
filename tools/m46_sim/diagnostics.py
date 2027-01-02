#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify a separate local Fast DDS publisher against the observed ARM64 rows."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import rclpy
from rclpy.utilities import get_rmw_implementation_identifier

TOPIC = "/sim/l3/diagnostics"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def observe(work):
    chain = json.loads((work/"chain.json").read_bytes())
    source = [json.loads(line) for line in (work/"sample.jsonl").read_bytes().splitlines()]
    require(os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
            and not os.environ.get("ROS_STATIC_PEERS") and 1 <= int(os.environ["ROS_DOMAIN_ID"]) <= 99
            and get_rmw_implementation_identifier() == "rmw_fastrtps_cpp", "localhost Fast DDS required")
    rclpy.init(args=[])
    node = rclpy.create_node("m46_witness", enable_rosout=False)
    received = []
    node.create_subscription(DiagnosticArray, TOPIC, received.append, 10)
    bundle = work/"L3"
    # Use the trusted source-tree launcher to verify the bundle before executing its reader.
    launcher = Path(__file__).resolve().parents[2]/"runtime/jetson/l3_run.py"
    cmd = [sys.executable, "-B", launcher, bundle, "--sha256", chain["manifest_sha256"],
           "--emulate", "--diagnostics"]
    try:
        with subprocess.Popen(cmd, stdout=subprocess.PIPE) as child:
            try:
                deadline = time.monotonic()+14
                while len(received) < len(source):
                    require(time.monotonic() < deadline, "missing or stale local diagnostics")
                    require(child.poll() in (None, 0), "diagnostic publisher failed")
                    rclpy.spin_once(node, timeout_sec=.05)
                output, _ = child.communicate(timeout=5)
                require(child.returncode == 0 and [json.loads(line) for line in output.splitlines()] == source,
                        "launcher output differs from ARM64")
            finally:
                if child.poll() is None:
                    child.kill()
        for record, message in zip(source, received, strict=True):
            status, = message.status
            fields = {v.key: json.loads(v.value) for v in status.values}
            require(status.hardware_id == "L3-SIM" and status.message == record["event"]
                    and status.level == (DiagnosticStatus.WARN if record["valid"] else DiagnosticStatus.STALE)
                    and fields == record and len(status.values) == len(record), "unexpected graph output")
        require(source[-1]["valid"] is False and "axes" not in source[-1], "stale snapshot after EOF")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    result = dict(chain, checks_passed=True, topic=TOPIC, rmw="rmw_fastrtps_cpp", diagnostic_rows=len(received),
                  diagnostics_cpu="host", final_event="END", final_valid=False, body_support="UNKNOWN")
    if (work/"rx/report.json").exists():
        result["register_rx"] = json.loads((work/"rx/report.json").read_text())
    with (work/"summary.json").open("x") as f:
        json.dump(result, f, indent=2, sort_keys=True)
        f.write("\n")
    print("PASS L3 local Fast DDS replay, final state invalid, no motion or restart permission.")


if __name__ == "__main__":
    observe(Path(sys.argv[1]))
