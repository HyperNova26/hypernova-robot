# SPDX-License-Identifier: Apache-2.0
"""Browser command fields shared by the local Gateway and the outbound SIM client."""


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


def parse_command(body, *, inject=False):
    """Validate the payload only. The Gateway owns authorization, tickets and replay."""
    action, params = body.get("action"), body.get("params", {})
    check(isinstance(action, str) and isinstance(params, dict), "요청 형식 오류")
    if inject:
        check(action in FAULTS and not params, "지원하지 않는 모의 시험입니다.")
    else:
        validate(action, params)
    return action, params
