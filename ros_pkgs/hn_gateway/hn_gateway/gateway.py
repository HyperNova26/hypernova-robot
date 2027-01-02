# SPDX-License-Identifier: Apache-2.0
"""Single-owner browser lease. All methods run on the patrol event loop."""
from collections import OrderedDict
import json
import math
import re
import secrets
import time

from hn_patrol.control import keyboard
from hn_patrol.report_worker import ReportSource


RUN_ACTIONS = {"arm", "pause", "resume", "return", "cancel", "confirm_position"}
QUEUE_ACTIONS = RUN_ACTIONS | {"enqueue", "schedule", "unschedule", "reorder", "delete"}
ACTIONS = {
    "save": {"name", "points", "home", "route_id"}, "approve": {"route_id", "token"},
    "delete": {"route_id"}, "enqueue": {"route_id", "scheduled_at"},
    "schedule": {"route_id", "scheduled_at", "weekdays"}, "unschedule": {"schedule_id"},
    "reorder": {"ids"}, "cancel": {"item_id", "run_id"},
    "ack": {"event_id", "note"},
    "confirm_position": {"run_id", "token"},
    "arm": {"run_id"}, "pause": {"run_id"}, "resume": {"run_id", "detour_token"}, "stop": set(),
    "return": {"run_id", "return_token"},
}
FAULTS = {"clear", "tilt", "collapse", "stale", "obstacle", "low_battery", "incident", "undock_failure",
          "estop", "reset_estop", "dock_failure", "charge_stalled", "station_unavailable", "bms"}
LEASE = 1.5
DEADMAN = 0.2


def check(condition, message):
    if not condition:
        raise ValueError(message)


def validate(action, params):
    """Keep malformed network values out of the SQLite parameter bindings."""
    # Editing or retiring a route can also cancel pending jobs and schedules.
    versioned = action in QUEUE_ACTIONS or (action == "save" and "route_id" in params)
    allowed = ACTIONS.get(action, set()) | ({"expected_queue_version"} if versioned else set())
    check(action in ACTIONS and params.keys() <= allowed, "지원하지 않는 명령 또는 필드입니다.")
    if action in RUN_ACTIONS:
        check("run_id" in params, "RUN_ID_REQUIRED")
        if action in ("resume", "return", "confirm_position") or (action == "cancel" and "item_id" not in params):
            check(bool(params["run_id"]), "RUN_ID_REQUIRED")
    if versioned:
        check("expected_queue_version" in params, "QUEUE_VERSION_REQUIRED")
    for key, value in params.items():
        if key == "run_id":
            check(value is None or isinstance(value, str), "실행 ID 오류")
        elif key.endswith("_id") or key == "expected_queue_version":
            check(type(value) is int and 0 <= value < 2**63, "항목 번호 또는 판본 오류")
        elif key in ("ids", "weekdays"):
            check(isinstance(value, list) and all(type(n) is int and 0 <= n < 2**63 for n in value),
                  "순서 또는 요일 오류")
        elif key in ("name", "token", "note", "detour_token", "return_token"):
            check(isinstance(value, str), "문자열이 필요합니다.")
        elif key == "points":
            check(isinstance(value, list) and all(isinstance(p, dict) for p in value), "지점 형식 오류")
    if action == "cancel" and "item_id" in params:
        check(params["item_id"] > 0, "취소 대상 오류")


class Gateway:
    """Deadlines always use real monotonic time, even at accelerated simulation speed."""

    mode = "MOCK"
    period = .05

    def __init__(self, patrol, simulator, *, speed=1, clock=time.monotonic):
        self.patrol, self.sim, self.clock, self.speed = patrol, simulator, clock, speed
        check(patrol.mode == self.mode and self.mode in ("MOCK", "SIM"), "WRONG_ENVIRONMENT")
        if self.mode == "MOCK":
            check(simulator.patrol is patrol and simulator.snapshot()["mode"] == self.mode, "WRONG_ENVIRONMENT")
        self.token = self.operator = None
        self.lease = self.motion = 0
        self.press_ready = False
        self._manual = None  # A dedicated campus SIM may install a guarded adapter.
        self.tickets = OrderedDict()
        self.replies = OrderedDict()
        # SQLite event numbers are local to a store. A restarted console
        # must never merge new rows into another run's browser cache.
        self.event_stream = secrets.token_hex(12)
        self.ack_version = 0
        # A live Patrol may outlast its console. Retire the previous adapter
        # on this same event loop, before a claim or the first scheduled tick.
        previous = getattr(patrol, "_gateway_owner", None)
        if previous is not None:
            previous._disconnect()
            self.replies, previous.replies = previous.replies, self.replies
        elif self.mode == "MOCK" and (patrol.state["queue_state"] == "ARMED"
                                      or simulator.manual or any(simulator.command)):
            self._disconnect()
        patrol._gateway_owner = self

    def _zero(self):
        self.motion = 0
        self.press_ready = False
        self.sim.teleop(0., 0., 0., False)

    def _disconnect(self):
        if getattr(self.patrol, "_gateway_owner", self) is not self:
            return  # Late server shutdown must not withdraw the new owner's control.
        self.token = self.operator = None
        self.lease = 0
        self.tickets.clear()
        # Preserve queue receipts for reconnecting clients, but strip approvals
        # and motion replies. Keep their IDs so a MOCK stimulus cannot repeat.
        for request_id, entry in self.replies.items():
            if entry and entry[2]:
                self.replies[request_id] = None
        self._zero()
        # Apply loss before another tab can claim control between two ticks.
        self._connection(False)

    def _connection(self, connected):
        self.sim.step(0., connected=connected)

    def snapshot(self):
        return self.sim.snapshot()

    def _command(self, request_id, action, params):
        return self.patrol.command(request_id, action, **params)

    def _expire(self, now):
        check(self.patrol._gateway_owner is self, "GATEWAY_REPLACED")
        if self.token and now >= self.lease:
            self._disconnect()
        if self.motion and now >= self.motion:
            self._zero()
        while self.tickets and now >= next(iter(self.tickets.values())) + LEASE:
            self.tickets.popitem(last=False)

    def tick(self, dt):
        self._expire(self.clock())
        self.sim.step(dt, connected=self.token is not None)

    def _owns(self, token):
        return bool(self.token and isinstance(token, str) and token.isascii()
                    and secrets.compare_digest(token, self.token))

    def _issue_ticket(self, token, now):
        if not self._owns(token):
            return None
        ticket = secrets.token_urlsafe(12)
        self.tickets[ticket] = now
        if len(self.tickets) > 64:
            self.tickets.popitem(last=False)
        return ticket

    def _heartbeat_ticket(self, token):
        """In-process event-loop client only. Skip the UI snapshot, retain its ticket rules."""
        now = self.clock()
        self._expire(now)
        with self.patrol.lock:
            return self._issue_ticket(token, now)

    def handle(self, op, token="", body=None):
        now = self.clock()
        self._expire(now)
        if op == "state":
            state = self.snapshot()
            state.update(event_stream=self.event_stream, ack_version=self.ack_version)
            ticket = self._issue_ticket(token, now)
            if ticket and self._manual and state["teleop"]["fresh"]:
                self._manual.acknowledge(ticket)
            state["session"] = {"owner": self.operator, "mine": bool(ticket), "ticket": ticket,
                                "speed": self.speed, "manual": bool(self.motion)}
            return state
        if op == "_report_source":
            return ReportSource.capture(self.patrol, body)
        if op == "report":
            return self.patrol.report(body)
        if op == "events":
            check(0 <= body < 2**63, "사건 순번 오류")
            return self.patrol.events(after=body)
        check(isinstance(body, dict), "JSON 객체가 필요합니다.")
        if op == "claim":
            check(not self.token, "다른 조종 세션이 사용 중입니다.")
            name = body.get("operator")
            check(isinstance(name, str) and 1 <= len(name.strip()) <= 32 and name.isprintable(),
                  "운영자 이름은 1~32자로 입력하세요.")
            self.operator, self.token = name.strip(), secrets.token_urlsafe(32)
            self.lease = now + LEASE
            self.heartbeat_seq = self.input_seq = 0
            self._connection(True)
            return {"token": self.token}
        if not self._owns(token):
            raise PermissionError("조종권이 없습니다. 상태를 확인하고 다시 요청하세요.")
        if op == "release":
            self._disconnect()
            return {}
        if self.mode != "MOCK" and (op == "inject" or (op == "teleop" and self._manual is None)):
            raise ValueError("SIM_CONTROL_UNAVAILABLE")
        if op in ("heartbeat", "teleop"):
            seq = body.get("seq")
            check(type(seq) is int and seq > 0, "순번이 필요합니다.")
        ticket = body.get("ticket")
        stamp = self.tickets.get(ticket) if isinstance(ticket, str) else None
        if op == "heartbeat":
            check(stamp is not None and seq > self.heartbeat_seq, "연결 확인 응답이 만료되었습니다.")
            self.heartbeat_seq = seq
            # A delayed heartbeat cannot extend the session by its queueing delay.
            self.lease = max(self.lease, stamp + LEASE)
            if self._manual:
                self._manual.heartbeat(stamp)
            return {}
        if op == "teleop":
            check(seq > self.input_seq, "이미 처리한 조종 입력입니다.")
            self.input_seq = seq
            if self._manual:
                return self._manual.handle(body, stamp, now)
            if body.get("pressed") is False:
                self._zero()
                self.press_ready = stamp is not None and now < stamp + DEADMAN
                return {}
            try:
                check(body.get("pressed") is True and self.press_ready, "조종 버튼을 놓고 다시 누르세요.")
                check(stamp is not None and now < stamp + DEADMAN, "조종 화면이 오래되었습니다.")
                v = [body.get(key) for key in ("vx", "vy", "wz")]
                check(all(type(x) in (float, int) and math.isfinite(x) for x in v)
                      and math.hypot(*v[:2]) <= 1 and abs(v[2]) <= 1.5, "속도 범위를 확인하세요.")
                if "keys" in body:
                    pressed, candidate = keyboard(body["keys"], deadman=body["pressed"])
                    check(pressed and candidate == tuple(v), "조종 키와 속도가 일치하지 않습니다.")
                    v = candidate
                check(self.sim.teleop(*v, True), "자동 실행을 보류한 뒤 정지와 가상 화면을 확인하세요.")
                self.motion = stamp + DEADMAN
            except (ValueError, TypeError, OverflowError):
                self._zero()
                raise
            return {}
        check(op in ("command", "inject"), "지원하지 않는 요청입니다.")
        request_id = body.get("request_id")
        check(isinstance(request_id, str) and re.fullmatch(r"[a-zA-Z0-9_-]{8,80}", request_id),
              "요청 ID가 올바르지 않습니다.")
        action, params = body.get("action"), body.get("params", {})
        check(isinstance(action, str) and isinstance(params, dict), "요청 형식 오류")
        if op == "command":
            validate(action, params)
            if action in ("arm", "return", "resume", "confirm_position"):
                check(not self.patrol.state.get("handoff"), "HANDOFF_PENDING")
            if action == "ack":
                params = dict(params, operator=self.operator)
        else:
            check(action in FAULTS and not params, "지원하지 않는 모의 시험입니다.")
        # The durable request log lives in Patrol. This cache also prevents
        # repeat side-effects (deadman withdrawal and simulation fault injection).
        key = json.dumps([op, action, params], sort_keys=True, allow_nan=False)
        if request_id in self.replies:
            check(self.replies[request_id] is not None, "REQUEST_SESSION_CHANGED")
            prior, reply, _ = self.replies[request_id]
            check(prior == key, "이미 사용한 요청 ID입니다.")
            return reply
        check(stamp is not None or action == "stop", "관제 상태를 새로 확인하세요.")
        if op == "inject":
            self.sim.inject(action)
            reply = {}
        else:
            reply = self._command(request_id, action, params)
            if action == "ack":
                # In-place updates do not advance the event tail. Notify
                # observers even when an old row has left the 100-row window.
                self.ack_version += 1
        # A failed run/version/ID check must not disturb the current owner.
        # No motion tick can run between the command and this invalidation.
        if action in {"stop", "pause", "cancel", "return", "resume", "arm", "confirm_position"} or op == "inject":
            self._zero()
            self.tickets.clear()
        session_only = op == "inject" or action in RUN_ACTIONS or action in ("save", "approve")
        self.replies[request_id] = (key, reply, session_only)
        if len(self.replies) > 512:
            self.replies.popitem(last=False)
        return reply
