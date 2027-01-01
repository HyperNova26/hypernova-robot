# SPDX-License-Identifier: Apache-2.0
"""v1 simulation link contract shared by the robot adapter and relay."""
from pathlib import Path
import re


OPERATIONS = frozenset({"map", "state", "events", "report", "claim", "release",
                        "heartbeat", "command", "teleop", "inject"})


def read_key(path):
    key = Path(path).read_text(encoding="ascii").strip()
    if not re.fullmatch(r"[A-Za-z0-9_-]{32,128}", key):
        raise ValueError("Expected a random 32–128 character base64url or hex key")
    return key
