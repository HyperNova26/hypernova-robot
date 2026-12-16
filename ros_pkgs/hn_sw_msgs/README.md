<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# hn_sw_msgs

2026-11-22 기준 초안입니다. SW 모듈(임무경로관리, 제어권명령관리, 안전 위협 관리, 로봇상태관리, 장치연동, 지도관리, 이벤트점검관리, 실행환경기록관리)과 관제 앱이 주고받는 ROS 2 message, service, action의 **정의만** 둡니다. 코드는 없습니다.

기준 문서는 SW팀 인터페이스 명세(노션, IF-01~IF-27)의 3.5절 "주요 메시지"와 5절 계약 표입니다. AICV팀이 만드는 위치추정·보행 상태 메시지는 [`hn_interfaces`](../hn_interfaces/)에 따로 있습니다(PR #32로 `main`에 병합). 이 패키지는 `hn_interfaces`에 의존하고(`package.xml`, `CMakeLists.txt`), 겹치는 이름은 그쪽 상수에 맞췄습니다(아래 "AICV·Nav2와 맞춘 것"). `feat/localization-status-fields`(아직 `main`에 없음)는 `LocalizationStatus`에 필드를 더한 제안이고, SW는 지금 `main`에도 있는 `status`만 씁니다.

누가 내고 받는지, QoS, 끊김 판단 시간, 모드 전환, 사유 코드는 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)에 있습니다.

## 들어 있는 것

| 구분 | 이름 | 토픽·서비스 | IF |
| --- | --- | --- | --- |
| 공통 값 | `Validity`, `ControlMode`, `CommandStatus`, `RunTarget`, `Reason` | 다른 메시지의 필드 | 명세 3.1, 3.3 |
| 임무·경로 | `Waypoint`, `Route`, `MissionStatus` | `/hn/mission/status` | 01 |
| | `WaypointEvent`, `TargetResult` | `/hn/mission/waypoint_event`, `/hn/inspection/target_result` | 16 |
| | srv `SubmitRoute`, `ApproveRoute` | `/hn/mission/submit_route`, `/hn/mission/approve_route` | 01 |
| | action `ExecuteMission` | `/hn/control/execute_mission` | 03 |
| 제어권 | `TeleopCmd`, `ControlState` | `/hn/control/teleop`, `/hn/control/state` | 02 |
| | `AppHeartbeat` | `/hn/app/heartbeat` | 02 (R-16) |
| | srv `RequestMode` | `/hn/control/request_mode` | 02 |
| | `SelectedSafeCmd` (명세의 `SelectedCmd`) | `/hn/control/cmd_vel_selected` | 04 |
| 안전 | `Hazard`, `HazardState` | `/hn/safety/hazard` | 05, 06 |
| | `SafetyVerdict` | `/hn/safety/verdict` | 04 |
| | `JointCommand` (관절 목표는 `hn_interfaces/JointTargets` 칸) | `/hn/safety/joint_cmd` | 21 |
| 상태·장치 | `RobotState` | `/hn/state/robot` | 10, 11, 22 |
| | `DeviceFault` | `/hn/device/fault` | 07 |
| 지도 | `MapInfo` | `/hn/map/info` | 13, 14 |
| 이벤트·기록 | `Event`, srv `AckEvent` | `/hn/event/stream`, `/hn/event/ack` | 18 |
| | srv `QueryRecord` | `/hn/record/query` | 19 |

AICV가 내거나 받는 [`hn_interfaces/JointTargets`](../hn_interfaces/msg/JointTargets.msg)(`/hn/policy/joint_targets`, IF-20), [`hn_interfaces/InspectionDetection`](../hn_interfaces/msg/InspectionDetection.msg)(`/hn/inspection/detection`, IF-17), srv [`hn_interfaces/RegisterMap`](../hn_interfaces/srv/RegisterMap.srv)(`/hn/map/register`, IF-24)은 SW가 먼저 정의했지만 2026-12-16에 `hn_interfaces`로 옮겼습니다(AICV 확인 전). `RegisterMap` 응답의 사유는 `Reason` 대신 `reason_code`, `reason_message`입니다.

관절·IMU·배터리는 표준 `sensor_msgs/JointState`, `Imu`, `BatteryState`를 씁니다(명세 3.5). 안전 위협 관리가 보행 정책에 넘기는 속도 명령은 AICV 인터페이스대로 표준 `/cmd_vel`(`geometry_msgs/Twist`)이라 이 패키지에 정의하지 않습니다(IF-20). 장치 진단(`/hn/device/health`, IF-08)은 표준 `diagnostic_msgs/DiagnosticArray`를 씁니다.

## 규칙

- **기본값은 안전한 쪽입니다.** ROS 메시지는 채우지 않은 숫자 필드가 0, bool이 false입니다. 그래서 0을 `Validity.UNAVAILABLE`, `RunTarget.MOCK`, `CommandStatus.NONE`, `JointCommand.MODE_DAMP`, `TargetResult.UNVISITED`로 두었습니다(옮긴 `hn_interfaces/InspectionDetection`도 0 = `UNKNOWN`). 명세의 enum 순서와 다르고, `CommandStatus.NONE`은 명세에 없던 값입니다. `RobotState.localization_status`의 0은 AICV 번호 그대로 `LocalizationStatus.STATUS_ACQUIRING`(아직 위치 못 잡음)입니다. `test/test_contract.py`가 이 기본값을 확인합니다(`InspectionDetection`은 `hn_interfaces/test/test_contract.py`).
- **관절은 이름으로 짝을 맞춥니다.** `hn_interfaces/JointTargets`는 `name` 배열을 함께 싣고, `JointCommand`는 이것을 `targets` 칸에 그대로 싣습니다. 정책(`policies/urdf_v1/policy_io.yaml`)은 hip×4 → thigh×4 → calf×4 순서이고 명세는 다리별 순서라서, 숫자 순서를 가정하지 않습니다.
- 모르는 실수 값은 `NaN`, 사유는 `Reason`(코드 + 화면 문장)으로 보냅니다(명세 3.1). 코드 목록은 [사유 코드](../../docs/interfaces/sw-contract.md#사유-코드)에 있습니다.
- 번호(상수)는 정하고 나면 바꾸거나 다른 뜻으로 재사용하지 않습니다. 필드를 바꾸면 보내는 쪽과 받는 쪽이 같은 정의로 다시 빌드해야 합니다.

## 빌드

`hn_interfaces`를 먼저 빌드해야 합니다(`--packages-up-to`가 같이 빌드합니다).

```bash
colcon build --base-paths ros_pkgs --packages-up-to hn_sw_msgs
source install/setup.bash
ros2 interface show hn_sw_msgs/msg/RobotState
python3 -m pytest --import-mode=importlib ros_pkgs/hn_interfaces/test ros_pkgs/hn_sw_msgs/test -q
```

두 패키지의 시험 파일 이름이 같아서(`test_contract.py`) 한 번에 돌릴 때는 `--import-mode=importlib`가 필요합니다. 호스트에 Isaac venv나 저장소 `.venv`가 켜져 있으면 `empy`를 찾지 못하므로 끄고 빌드합니다.

## AICV·Nav2와 맞춘 것

2026-12-16 기준입니다. AICV `hn_interfaces`(`main`, PR #32), [ADR-0004](../../docs/decisions/0004-locomotion-status-topic.md), [ADR-0006](../../docs/decisions/0006-pair360-map-frame.md)과 `feat/localization-status-fields` README의 "Nav2 연결(계획)"을 기준으로 맞췄습니다. AICV가 정한 토픽 이름, 타입, 번호는 SW가 다시 정의하거나 이름을 바꾸지 않고 그대로 받습니다. Nav2 쪽은 모두 표준 타입이라 이 패키지에 새 정의를 두지 않습니다.

| 항목 | 정한 것 |
| --- | --- |
| 토픽 이름 | `/hn/`은 SW 토픽에만 붙입니다. 예외로 SW가 제안해 `hn_interfaces`로 옮긴 `/hn/policy/joint_targets`, `/hn/inspection/detection`, `/hn/map/register`는 지금 이름을 유지하고 최종 이름은 AICV가 정합니다. AICV·Nav2 토픽(`/localization/*`, `/locomotion/status`, `/cmd_vel`, `/map` 등)은 원래 이름 그대로 씁니다. 예외는 Nav2 속도 출력 하나로, `/cmd_vel`을 안전 위협 관리만 내도록 `/cmd_vel_nav`로 remap합니다(아래 속도 명령, AICV 합의 필요) |
| 좌표 이름 | 지도 프레임은 `pair360_map`([ADR-0006](../../docs/decisions/0006-pair360-map-frame.md) Proposed), 몸체 프레임은 `trunk`. 명세의 `map`, `base_link`에 해당합니다 |
| 위치추정 신뢰도 (IF-09) | 숫자 점수 대신 AICV `LocalizationStatus.status`를 `RobotState.localization_status`(`uint8`)로 그대로 옮기고, 값은 `LocalizationStatus.STATUS_*` 상수로 읽습니다. `STATUS_TRACKING`이 아니면 `pose_validity`를 VALID가 아니게 둡니다. 타입을 통째로 넣지 않은 것은 `feat/localization-status-fields`가 필드를 더해도 `RobotState` 형식이 바뀌지 않게 하려는 것입니다. `fitness` 기준값은 AICV 실험값이라 SW에서 정하지 않습니다([계약 문서](../../docs/interfaces/sw-contract.md)와 같음) |
| 위험 종류 이름 | AICV 상태와 대응하는 `Hazard.TYPE_*`는 이름을 그쪽 상수에 맞췄습니다: `TYPE_TILTING`(`LocomotionStatus.CODE_TILTING`), `TYPE_FALLEN`(`CODE_FALLEN`), `TYPE_STALE_INPUT`(`CODE_STALE_INPUT` 외), `TYPE_LOCALIZATION_LOST`(`LocalizationStatus.STATUS_LOST`, `STATUS_DEGRADED`). 번호는 SW 번호 그대로이고 AICV 번호와 같지 않습니다. 1:1이 아닌 대응은 [`Hazard.msg`](msg/Hazard.msg) 주석에 적었습니다 |
| 속도 명령 | 보행 정책은 AICV 표대로 표준 `/cmd_vel`(`Twist`)을 받습니다. `/cmd_vel`은 안전 위협 관리 하나만 냅니다. Nav2 속도 출력은 `/cmd_vel_nav`로 remap해 제어권명령관리가 Teleop 입력과 함께 받고, 고른 명령(`SelectedSafeCmd`)을 안전 위협 관리에 넘깁니다. 보행 정책 쪽 이름과 타입은 바꾸지 않습니다 |
| 경로 추종 (IF-15) | 앱은 Nav2에 직접 목표를 주지 않고, `SubmitRoute`·`ApproveRoute`로 임무경로관리에 승인받은 뒤 임무경로관리가 Nav2 표준 action(`NavigateToPose` 또는 `FollowWaypoints`)을 부릅니다. AICV 표의 "앱 → Nav2"와 다르므로 합의가 필요합니다 |
| 2D 지도 | `/map`(표준 `OccupancyGrid`)은 Nav2 map server가 AICV 지도 파일로 냅니다. 지도관리는 `/map`을 내지 않고 앱 표시용 `MapInfo`만 냅니다 |
| 재위치추정 (R-13) | 앱 → 위치추정 표준 `/initialpose`(`PoseWithCovarianceStamped`) |
| SIM 전용 기능 | `/sim/inject_fault`(`hn_interfaces/srv/InjectFault`, clear·reset 포함)는 AICV 검증용입니다. SW 노드는 쓰지 않고, SW 통합 시험 스크립트에서 위험 상황을 만들 때만 부릅니다([계약 문서](../../docs/interfaces/sw-contract.md#sim과-실기)) |

## 정하지 않은 것

- `Hazard.TYPE_*` 번호 목록은 초안입니다.
- `LocalizationStatus`의 `STATUS_ACQUIRING`, `STATUS_STALE_INPUT`, `STATUS_INPUT_TIMEOUT`을 어느 `Hazard.TYPE_*`로 옮길지는 정하지 않았습니다. 지금은 `pose_validity`가 VALID가 아니게 되어 Auto를 보류하는 것까지만 정했습니다.
- 위치추정 결과에 지도 버전이 없습니다(IF-09).
- 경로 보정(통행 불가 구간만 고치기, IF-15)의 양식은 AICV팀과 정할 항목이라 넣지 않았습니다.
- `hn_interfaces/InspectionDetection`은 틀만 정했습니다. 이상 유형 목록과 낮은 신뢰도 결과를 어떻게 처리할지는 AICV팀과 정해야 합니다(IF-17).
- 보행 정책을 ROS로 연결하는 쪽, 모터 제어 경로(MCU 경유 여부)에 따라 `JointCommand`와 `hn_interfaces/JointTargets` 필드가 바뀔 수 있습니다.
