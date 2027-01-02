# SPDX-License-Identifier: Apache-2.0
"""v1 simulation link contract shared by the robot adapter and relay."""
import hashlib
from ipaddress import IPv4Address
from pathlib import Path
import re
from urllib.parse import urlsplit


OPERATIONS = frozenset({"map", "state", "events", "report", "report_part", "claim", "release",
                        "heartbeat", "command", "teleop", "inject"})
RESERVED = frozenset({"stop", "revoke", "release", "key_up"})


def queue_kind(op, body):
    """Use the same withdrawal classes for relay capacity and SIM dispatch."""
    if op == "command" and isinstance(body, dict) and body.get("action") == "stop":
        return "stop"
    # Preparing manual control also sends pressed=False. It must wait in order.
    if (op == "teleop" and isinstance(body, dict) and body.get("pressed") is False
            and body.get("prepare") is not True):
        return "key_up"
    return op


def console_origin(origin):
    """One canonical origin for browser Host/Origin checks, WSS, HTTPS and CSP."""
    if not isinstance(origin, str) or not re.fullmatch(r"https://[a-z0-9.-]+(?::[1-9][0-9]{0,4})?", origin):
        raise ValueError("Expected a lowercase HTTPS origin without credentials, path or query")
    url = urlsplit(origin)
    host = url.hostname
    if (not host or len(host) > 253 or url.port == 443
            or not all(re.fullmatch(r"[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?", part) for part in host.split("."))):
        raise ValueError("Expected a canonical HTTPS origin, omit the default :443")
    # Browsers normalize short numeric addresses. Never authorize a different spelling.
    if re.fullmatch(r"[0-9]+|0x[0-9a-f]*", host.split(".")[-1]):
        if IPv4Address(host).is_unspecified:
            raise ValueError("A wildcard bind address is not a console address")
    return url


def read_key(path):
    key = Path(path).read_text(encoding="ascii").strip()
    if not re.fullmatch(r"[A-Za-z0-9_-]{32,128}", key):
        raise ValueError("Expected a random 32–128 character base64url or hex key")
    return key


READ = frozenset({"map", "state", "events", "report", "report_part"})
ALLOWED = {"observer": READ, "supervisor": READ | {"revoke"}, "operator": OPERATIONS}
MAX_CLIP = 8 * 1024 * 1024


def validate_clip(meta, data):
    if not isinstance(meta, dict) or set(meta) != {
        "id", "store_id", "event_id", "run_id", "kind", "at", "before_ms", "after_ms", "window_ms",
        "frames", "fps", "complete", "sha256", "size", "source",
    }:
        raise ValueError("Invalid clip metadata")

    def text(key, pattern):
        return isinstance(meta[key], str) and re.fullmatch(pattern, meta[key])

    def integer(key, lo, hi):
        return type(meta[key]) is int and lo <= meta[key] <= hi

    if (not all(text(k, r"[0-9a-f]{32}") for k in ("id", "store_id"))
            or not integer("event_id", 1, 2**63 - 1) or not text("kind", r"[A-Z0-9_]{1,80}")
            or (meta["run_id"] is not None and not text("run_id", r"[a-zA-Z0-9_-]{1,128}"))
            or type(meta["at"]) not in (int, float) or not 0 <= meta["at"] <= 4102444800
            or not integer("window_ms", 1, 60000) or not integer("fps", 1, 60)
            or not integer("frames", 1, 7201)
            or any(not integer(key, 0, meta["window_ms"]) for key in ("before_ms", "after_ms"))
            or type(meta["complete"]) is not bool or meta["source"] not in ("MOCK", "SIM")
            or (meta["complete"] and not meta["before_ms"] == meta["after_ms"] == meta["window_ms"])
            or (meta["frames"] - 1) * 1000 != (meta["before_ms"] + meta["after_ms"]) * meta["fps"]
            or not integer("size", 1, MAX_CLIP) or len(data) != meta["size"]
            or not data.startswith(b"\x1aE\xdf\xa3") or b"webm" not in data[:128]
            or hashlib.sha256(data).hexdigest() != meta["sha256"]):
        raise ValueError("Invalid simulation clip")
