# SPDX-License-Identifier: Apache-2.0
"""A fixed SIM indicator panel. Store enough pixels to repeat the decision offline."""
import base64
import hashlib
import math

from .store import encode


def panel_frame(level):
    """16x16 mono8 target with dark and bright reference strips and a central lamp."""
    if type(level) is not int or not 0 <= level <= 255:
        raise ValueError("PANEL_LEVEL")
    return bytes(20 if x < 4 else 235 if x >= 12 else level if 4 <= y < 12 else 100
                 for y in range(16) for x in range(16))


def classify_panel(frame):
    """Unseen, low-contrast and indeterminate targets cannot pass a checkpoint."""
    record = dict(source="SIM_PANEL", target_id="panel", format="mono8", width=16, height=16,
                  result="UNKNOWN", reason="MISSING", sha256=None, pixels_b64=None, intensity=None)
    if frame is None:
        return record
    if type(frame) is not bytes or len(frame) != 256:
        raise ValueError("PANEL_FRAME")
    dark = sum(frame[i] for i in range(256) if i % 16 < 4) / 64
    bright = sum(frame[i] for i in range(256) if i % 16 >= 12) / 64
    lamp = sum(frame[y * 16 + x] for y in range(4, 12) for x in range(4, 12)) / 64
    record.update(sha256=hashlib.sha256(frame).hexdigest(), pixels_b64=base64.b64encode(frame).decode(),
                  intensity=lamp, reason="AMBIGUOUS")
    # SIM fixture thresholds only. A covered lens must not look like an unlit lamp.
    if dark <= 50 and bright >= 205:
        if lamp <= 80:
            record.update(result="NORMAL", reason="DARK")
        elif lamp >= 175:
            record.update(result="INCIDENT", reason="LIT")
    return record


def evidence_id(record):
    """Bind the captured pixels and their run-specific metadata to the visit."""
    return "sim://panel/" + hashlib.sha256(encode(record).encode()).hexdigest()


def verify_inspection(event, visit):
    """Check the event and the independently persisted visit, then replay the classifier."""
    try:
        d = event["detail"]
        record = d["inspection"]
        encoded = record["pixels_b64"]
        frame = None if encoded is None else base64.b64decode(encoded, validate=True)
        expected = classify_panel(frame)
        captured = record["captured_at"]
        valid = (all(record[k] == v for k, v in expected.items())
                 and event["run_id"] == visit["run_id"] == record["run_id"]
                 and event["kind"] == visit["result"] == record["result"]
                 and d["evidence"] == visit["evidence"] == evidence_id(record)
                 and d["name"] == visit["name"] == record["waypoint"]
                 and d["attempt"] == visit["attempt"] == record["attempt"]
                 and d["goal_id"] == visit["goal_id"] == record["goal_id"]
                 and visit["idx"] == record["waypoint_index"]
                 and d["source"] == "SIM" and d["captured_at"] == captured
                 and len(record["pose"]) == 3 and record["pose"][:2] == d["xy"]
                 and all(math.isfinite(x) for x in record["pose"])
                 and (captured is None if frame is None else
                      type(captured) in (float, int) and 0 <= captured <= visit["at"] <= event["at"]))
        if valid:
            return record
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError("INSPECTION_EVIDENCE") from exc
    raise ValueError("INSPECTION_EVIDENCE")
