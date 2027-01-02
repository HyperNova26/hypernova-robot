# SPDX-License-Identifier: Apache-2.0
"""Pace immutable report snapshots one page at a time on the control connection."""
import base64
from dataclasses import dataclass
import json
import secrets
import time

# One outstanding, pull-based page per transfer. The relay's normal limits
# remain unchanged. Limit aggregate memory even if a browser abandons a read.
PAGE_BYTES = 32 * 1024
MAX_REPORT = 32 * 1024**2
MAX_READERS = 4
IDLE_SECONDS = 30


@dataclass
class Snapshot:
    run_id: str
    key: str
    raw: bytes
    deadline: float
    offset: int = 0


class ReportPages:
    """Owned by one robot connection. A new login cannot resume an old snapshot."""
    def __init__(self):
        self.active = {}

    def remaining(self):
        return max(0., min(s.deadline for s in self.active.values()) - time.monotonic())

    def expire(self, sessions):
        now = time.monotonic()
        for owner, snap in list(self.active.items()):
            if owner not in sessions or snap.deadline <= now:
                del self.active[owner]

    def begin(self, session, run_id, raw):
        if len(raw) > MAX_REPORT:
            raise ValueError("보고서 크기 한도를 초과했습니다.")
        self.active.pop(session, None)
        if len(raw) <= PAGE_BYTES:
            return json.loads(raw)
        if len(self.active) >= MAX_READERS:
            raise ValueError("진행 중인 보고서 조회가 많습니다. 잠시 후 다시 시도하세요.")
        self.active[session] = snap = Snapshot(run_id, secrets.token_hex(16), raw, 0.)
        return self._take(session, snap)

    def resume(self, session, body):
        snap = self.active.get(session)
        if (not snap or snap.deadline <= time.monotonic() or not isinstance(body, dict)
                or type(body.get("offset")) is not int
                or body != dict(run_id=snap.run_id, snapshot=snap.key, offset=snap.offset)):
            raise ValueError("보고서 조회가 만료되었거나 순서가 다릅니다.")
        return self._take(session, snap)

    def _take(self, session, snap):
        start = snap.offset
        part = snap.raw[start:start+PAGE_BYTES]
        snap.offset += len(part)
        snap.deadline = time.monotonic()+IDLE_SECONDS
        if snap.offset == len(snap.raw):
            del self.active[session]
        return dict(run_id=snap.run_id, snapshot=snap.key, offset=start, size=len(snap.raw),
                    report_part=base64.b64encode(part).decode("ascii"))
