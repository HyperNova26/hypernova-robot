# SPDX-License-Identifier: Apache-2.0
"""Operator-facing explanations derived from an immutable patrol report."""
from .inspection import verify_inspection


def unfinished(report):
    """Identify required points by index, including repeated waypoint names.

    Keep the original missed[] list for existing clients. A canceled HOME
    segment is not proof that the independently requested return failed.
    """
    if report["missed"] is None:
        return None
    run = report["run"]
    visits = {}
    for visit in report["visits"]:
        visits[visit["idx"]] = visit
    unconfirmed = {e["detail"].get("goal_id"): e for e in report["events"] if e["kind"] == "UNKNOWN"}
    rows = []
    for idx, point in enumerate(report["segments"]):
        if not point["required"]:
            continue
        visit = visits.get(idx)
        if visit and visit["result"] != "UNKNOWN":
            continue
        row = dict(idx=idx, name=point["name"], status="UNVISITED", reason=run["reason"] or "PENDING")
        if visit:
            row.update(status="UNCONFIRMED", reason="INSPECTION_UNKNOWN", attempt=visit["attempt"])
            event = unconfirmed.get(visit["goal_id"])
            if event and "inspection" in event["detail"]:
                try:
                    panel = verify_inspection(event, visit)
                except ValueError:
                    row["reason"] = "INSPECTION_EVIDENCE"
                else:
                    row.update(event_id=event["id"], reason=panel["reason"])
                    if event["detail"].get("reason") == "INSPECTION_TIMEOUT" and panel["reason"] == "MISSING":
                        row["reason"] = "INSPECTION_TIMEOUT"
        elif run["reason"] == "EARLY_RETURN" and point["name"] == "HOME":
            row["status"] = "RETURN_SUBSTITUTED"
        rows.append(row)
    return rows
