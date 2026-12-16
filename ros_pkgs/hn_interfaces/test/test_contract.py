# SPDX-License-Identifier: Apache-2.0
"""메시지 번호 계약 시험. 번호는 앱이 분기하는 값이라 바뀌거나 재사용되면 안 됩니다(ADR-0004, ros_pkgs/hn_interfaces/README.md).

빌드된 hn_interfaces가 있는 환경(컨테이너)에서만 돕니다. rclpy 통신은 쓰지 않습니다.
번호를 일부러 바꾸는 경우(예: 새 번호 추가)에는 이 표를 같이 고치고, ADR을 거칩니다.
"""
import pytest

msgs = pytest.importorskip("hn_interfaces.msg")
srvs = pytest.importorskip("hn_interfaces.srv")

LOCALIZATION_STATUS = {          # S-005 코드 표(PR #24 대시보드 README)
    "STATUS_ACQUIRING": 0, "STATUS_TRACKING": 1, "STATUS_DEGRADED": 2,
    "STATUS_LOST": 3, "STATUS_STALE_INPUT": 4, "STATUS_INPUT_TIMEOUT": 5,
}
INJECT_FAULT_KINDS = {           # 시뮬레이터 하네스(policies/route_walk/state_scenarios.py)가 받는 값
    "KIND_COLLAPSE": "collapse", "KIND_FLIP": "flip", "KIND_STALE": "stale", "KIND_TILT": "tilt", "KIND_PUSH": "push",
    "KIND_CLEAR": "clear", "KIND_RESET": "reset",
}
INSPECTION_DETECTION = {         # SW 제안(hn_sw_msgs에서 옮김, AICV 확인 전). 0 = UNKNOWN이 '이상 없음'으로 읽히지 않게
    "UNKNOWN": 0, "NORMAL": 1, "ANOMALY": 2,
}
LOCOMOTION_STATUS = {            # ADR-0004
    "CODE_INITIALIZING": 0, "CODE_STANDING": 1, "CODE_WALKING": 2, "CODE_TILTING": 3,
    "CODE_SLIPPING": 4, "CODE_FALLEN": 5, "CODE_STALE_INPUT": 6,
    "SEVERITY_OK": 0, "SEVERITY_WARN": 1, "SEVERITY_ERROR": 2, "SEVERITY_STALE": 3,
}


def constants(cls):
    return {k: getattr(cls, k) for k in dir(cls) if k.isupper() and isinstance(getattr(cls, k), int)}


def test_localization_status_numbers_are_fixed():
    assert constants(msgs.LocalizationStatus) == LOCALIZATION_STATUS


def test_locomotion_status_numbers_are_fixed():
    assert constants(msgs.LocomotionStatus) == LOCOMOTION_STATUS


def test_localization_status_layout_matches_dashboard_assumption():
    """S-006 대시보드(PR #24)는 header와 정수 필드 `status`를 읽습니다. 이 둘이 바뀌면 대시보드가 상태를 못 읽습니다."""
    fields = msgs.LocalizationStatus.get_fields_and_field_types()
    assert list(fields) == ["header", "status"]
    assert fields["status"] == "uint8"


def test_inject_fault_kinds_and_fields():
    req, res = srvs.InjectFault.Request, srvs.InjectFault.Response
    kinds = {k: getattr(req, k) for k in dir(req) if k.startswith("KIND_")}
    assert kinds == INJECT_FAULT_KINDS
    assert req.get_fields_and_field_types() == {"kind": "string", "magnitude": "double", "duration_s": "double",
                                                "direction_deg": "double"}
    assert res.get_fields_and_field_types() == {"accepted": "boolean", "message": "string", "sim_time_s": "double"}


def test_inspection_detection_numbers_are_fixed_and_default_unknown():
    assert constants(msgs.InspectionDetection) == INSPECTION_DETECTION
    assert msgs.InspectionDetection().result == msgs.InspectionDetection.UNKNOWN


def test_moved_sw_proposals_do_not_reference_hn_sw_msgs():
    """SW가 먼저 정의해 옮긴 정의는 hn_sw_msgs를 참조하지 않습니다(순환 의존). RegisterMap 사유는 두 문자열 칸으로 풉니다."""
    res = srvs.RegisterMap.Response
    assert res.get_fields_and_field_types() == {"success": "boolean", "map_id": "string", "map_version": "string",
                                                "reason_code": "string", "reason_message": "string"}
    for cls in (msgs.JointTargets, msgs.InspectionDetection, srvs.RegisterMap.Request, res):
        assert not any("hn_sw_msgs" in t for t in cls.get_fields_and_field_types().values())


def test_joint_targets_fields_are_fixed():
    """hn_sw_msgs/JointCommand.targets가 이 메시지를 그대로 싣습니다. 필드가 바뀌면 JointCommand를 쓰는 쪽도 다시 빌드해야 합니다."""
    assert msgs.JointTargets.get_fields_and_field_types() == {
        "header": "std_msgs/Header", "name": "sequence<string>", "position": "sequence<float>",
        "velocity": "sequence<float>", "kp": "sequence<float>", "kd": "sequence<float>", "effort": "sequence<float>"}
