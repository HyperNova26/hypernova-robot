# SPDX-License-Identifier: Apache-2.0
"""SW 정의 계약 시험(2026-12-17 hn_sw_msgs에서 합침). 빌드된 hn_interfaces가 있는 환경에서만 돕니다(rclpy 통신은 쓰지 않음).

채우지 않은 메시지(기본값 0·false)가 '정상·허용·실물·움직여라'로 읽히지 않는지 확인합니다.
AICV 상태(LocomotionStatus, LocalizationStatus)와 대응하는 이름이 그쪽 상수 이름과 어긋나지 않는지도 확인합니다.
번호를 바꾸거나 더할 때는 이 표와 README를 같이 고칩니다.
"""
import pytest

msgs = pytest.importorskip("hn_interfaces.msg")
srvs = pytest.importorskip("hn_interfaces.srv")
aicv = msgs   # AICV 정의도 같은 패키지에 있습니다

HAZARD_TYPES = {
    "TYPE_NONE": 0, "TYPE_ESTOP": 1, "TYPE_DEVICE_FAULT": 2, "TYPE_MCU_LINK_LOSS": 3,
    "TYPE_TILTING": 4, "TYPE_FALLEN": 5, "TYPE_LOCALIZATION_LOST": 6, "TYPE_STALE_INPUT": 7,
    "TYPE_JOINT_LIMIT": 8, "TYPE_STALLED": 9, "TYPE_LOW_BATTERY": 10, "TYPE_APP_LINK_LOSS": 11,
}


def constants(cls):
    return {k: getattr(cls, k) for k in dir(cls) if k.isupper() and isinstance(getattr(cls, k), int)}


def test_unfilled_messages_default_to_safe_side():
    assert msgs.Validity().value == msgs.Validity.UNAVAILABLE
    assert msgs.RunTarget().value == msgs.RunTarget.MOCK
    assert msgs.ControlMode().value == msgs.ControlMode.IDLE
    assert msgs.CommandStatus().value == msgs.CommandStatus.NONE
    assert msgs.JointCommand().mode == msgs.JointCommand.MODE_DAMP
    assert msgs.TargetResult().result == msgs.TargetResult.UNVISITED
    assert msgs.SafetyVerdict().allowed is False
    assert msgs.TeleopCmd().deadman is False
    assert msgs.DeviceFault().mcu_link == msgs.DeviceFault.LINK_UNKNOWN
    assert msgs.HazardState().resumable is False
    assert msgs.SafetyVerdict().resumable is False
    assert msgs.SafetyVerdict().stop_confirmed is False
    assert msgs.SafetyVerdict().hazard_type == msgs.Hazard.TYPE_NONE == 0
    assert msgs.RobotState().localization_status == aicv.LocalizationStatus.STATUS_ACQUIRING


def test_request_mode_zero_is_not_a_request():
    assert 0 not in constants(srvs.RequestMode.Request).values()


def test_enum_numbers_are_fixed():
    assert constants(msgs.Validity) == {"UNAVAILABLE": 0, "VALID": 1, "STALE": 2, "INVALID": 3}
    assert constants(msgs.ControlMode) == {"IDLE": 0, "AUTO": 1, "TELEOP": 2, "PAUSED": 3, "ESTOP": 4, "ERROR": 5}
    assert constants(msgs.RunTarget) == {"MOCK": 0, "SIM": 1, "REAL": 2}
    assert constants(msgs.JointCommand) == {"MODE_DAMP": 0, "MODE_HOLD": 1, "MODE_CUT": 2, "MODE_ACTIVE": 3}
    hazard_types = {k: v for k, v in constants(msgs.Hazard).items() if k.startswith("TYPE_")}
    assert hazard_types == HAZARD_TYPES
    severities = {k: v for k, v in constants(msgs.Hazard).items() if k.startswith("SEVERITY_")}
    assert severities == {"SEVERITY_INFO": 0, "SEVERITY_WARN": 1, "SEVERITY_ERROR": 2, "SEVERITY_STALE": 3,
                          "SEVERITY_CRITICAL": 4}


def test_hazard_severity_matches_aicv():
    """Hazard 심각도 0~3은 AICV LocomotionStatus(= DiagnosticStatus level)와 번호가 같습니다(2026-12-23, #28 리뷰)."""
    L, H = aicv.LocomotionStatus, msgs.Hazard
    assert (H.SEVERITY_INFO, H.SEVERITY_WARN, H.SEVERITY_ERROR, H.SEVERITY_STALE) == \
           (L.SEVERITY_OK, L.SEVERITY_WARN, L.SEVERITY_ERROR, L.SEVERITY_STALE)


def test_joint_command_carries_joint_targets():
    """JointCommand는 관절 목표를 JointTargets로 싣고, mode·reason만 따로 둡니다."""
    fields = msgs.JointCommand.get_fields_and_field_types()
    assert fields == {"header": "std_msgs/Header", "mode": "uint8", "targets": "hn_interfaces/JointTargets",
                      "reason": "hn_interfaces/Reason"}
    assert msgs.JointCommand().mode == msgs.JointCommand.MODE_DAMP
    assert list(msgs.JointCommand().targets.name) == []


def test_robot_state_localization_status_holds_aicv_value():
    """RobotState.localization_status는 hn_interfaces/LocalizationStatus.status를 그대로 옮긴 uint8입니다."""
    assert msgs.RobotState.get_fields_and_field_types()["localization_status"] == "uint8"
    assert aicv.LocalizationStatus.get_fields_and_field_types()["status"] == "uint8"


@pytest.mark.parametrize("hazard, aicv_cls, aicv_const", [
    ("TYPE_TILTING", "LocomotionStatus", "CODE_TILTING"),
    ("TYPE_FALLEN", "LocomotionStatus", "CODE_FALLEN"),
    ("TYPE_STALE_INPUT", "LocomotionStatus", "CODE_STALE_INPUT"),
    ("TYPE_LOCALIZATION_LOST", "LocalizationStatus", "STATUS_LOST"),
])
def test_hazard_names_follow_aicv_constants(hazard, aicv_cls, aicv_const):
    """AICV 상태와 대응하는 위험은 이름 끝을 그쪽 상수와 맞춥니다. 번호는 서로 다르며 맞추지 않습니다."""
    assert hasattr(msgs.Hazard, hazard)
    assert hasattr(getattr(aicv, aicv_cls), aicv_const)
    assert hazard.endswith(aicv_const.split("_", 1)[1])
