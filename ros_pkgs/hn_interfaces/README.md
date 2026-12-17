<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# hn_interfaces

2026-12-17 기준입니다. 로봇(AICV)과 SW 모듈·관제 앱이 주고받는 ROS 2 message, service, action과 시뮬레이터 시험용 service의 **정의만** 둡니다. SW팀 정의는 2026-12-17에 `hn_sw_msgs`에서 이 패키지로 합쳤습니다([SW 정의](#sw-정의), [ADR-0007](../../docs/decisions/0007-merge-sw-interfaces.md) Proposed). 코드는 없습니다. 통신은 Fast DDS를 쓰기로 SW팀과 정했습니다(2026-11-18, `docker/fastdds.xml`).

## 들어 있는 것

AICV가 정의했거나 AICV가 내거나 받는 정의입니다. SW 모듈·관제 앱 사이의 정의는 아래 [SW 정의](#sw-정의)에 있습니다.

| 종류 | 이름 | 토픽 | 상태 | 기준 문서 |
| --- | --- | --- | --- | --- |
| message | [`LocalizationStatus`](msg/LocalizationStatus.msg) | `/localization/status` | 제안(2026-11-19). 번호는 S-005 표를 따랐고 필드는 대시보드가 가정한 `header` + `uint8 status`뿐입니다. 대시보드의 판정 노드(`ros_pkgs/operator/localization_dashboard/adapters/localization_status.py`)가 발행합니다(2026-12-17, PR #31) | S-005, [인터페이스 문서](../../docs/interfaces/localization-status.md) |
| message | [`LocomotionStatus`](msg/LocomotionStatus.msg) | `/locomotion/status` | 제안(ADR-0004 Proposed). 시뮬레이터에서 발행을 확인했습니다 | [인터페이스 문서](../../docs/interfaces/locomotion-status.md), [ADR-0004](../../docs/decisions/0004-locomotion-status-topic.md) |
| service | [`InjectFault`](srv/InjectFault.srv) | `/sim/inject_fault` | 시험용(2026-11-19). 시뮬레이터 하네스만 제공하고 실기에는 없습니다. SW팀 앱이 쓰는 인터페이스가 아닙니다 | [인터페이스 문서의 직접 실행해 보기](../../docs/interfaces/locomotion-status.md#직접-실행해-보기) |
| message | [`JointTargets`](msg/JointTargets.msg) | `/ai/policy/joint_targets` | 제안: SW가 먼저 정의해 옮김, AICV 확인 전(2026-12-16). 보행 정책(AICV) → 안전 위협 관리. 안전 검사를 거친 명령은 `JointCommand.targets`로 장치연동에 갑니다 | [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md) (IF-20) |
| message | [`InspectionDetection`](msg/InspectionDetection.msg) | `/ai/inspection/detection` | 제안: SW가 먼저 정의해 옮김, AICV 확인 전(2026-12-16). AICV 점검 모델 → 이벤트점검관리 | [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md) (IF-17) |
| service | [`RegisterMap`](srv/RegisterMap.srv) | `/ai/map/register` | 제안: SW가 먼저 정의해 옮김, AICV 확인 전(2026-12-16). AICV → 지도관리. 응답의 사유는 `Reason` 대신 `reason_code`, `reason_message` 두 칸입니다(`hn_sw_msgs`와 패키지가 나뉘어 있던 때 순환 의존을 피하려고 정함) | [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md) (IF-24) |

## 고정 토픽 목록

로봇(AICV)과 SW 모듈·앱·대시보드 사이를 오가는 토픽을 모은 표입니다. SW 모듈·관제 앱 사이의 `/sw/` 토픽은 [SW 정의](#sw-정의) 표에 있습니다. 표준 인터페이스가 있는 것(`cmd_vel`, `odom`, `map`, Nav2의 action 등)은 새로 정의하지 않고 표준 타입을 씁니다. S-005 행은 S-005 인터페이스 그림(`localization-dashboard-interface`)과 PR #24 대시보드 README의 표를 옮긴 것입니다.

| 토픽 | 타입 | 좌표·비고 | 출처 | 정의 |
| --- | --- | --- | --- | --- |
| `/lidar/points` | `sensor_msgs/msg/PointCloud2` | frame `mlx_lidar`. ML-X 센서 드라이버가 냅니다 | S-005 | 표준 |
| `/localization/odometry` | `nav_msgs/msg/Odometry` | `pair360_map` → `mlx_lidar` | S-005 | 표준 |
| `/localization/status` | `hn_interfaces/msg/LocalizationStatus` | 상태 번호 0–5 | S-005 | **이 패키지** |
| `/localization/reference_map` | `sensor_msgs/msg/PointCloud2` | 시작할 때 1회, transient-local(대시보드 README) | S-005 | 표준 |
| `/tf` | `tf2_msgs/msg/TFMessage` | `pair360_map` → `mlx_lidar`, odometry와 같은 시각. LIO 어댑터 내부 TF는 `/tf` 밖 | S-005 | 표준 |
| `/locomotion/status` | `hn_interfaces/msg/LocomotionStatus` | 상태 번호 0–6, QoS reliable + transient_local | G-006 | **이 패키지** |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 보행 정책 입력(m/s, rad/s). SW 안전 위협 관리만 냅니다(SW 제안, AICV 합의 필요) | SW 계약 IF-20 | 표준 |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | Nav2 속도 출력을 remap한 이름. SW 제어권명령관리가 받습니다. **AICV 합의 필요** | SW 계약 IF-26 | 표준 |
| `/ai/policy/joint_targets` | `hn_interfaces/msg/JointTargets` | 보행 정책 → SW 안전 위협 관리. 배열은 `name`과 같은 순서 | SW 계약 IF-20 | **이 패키지**(제안) |
| `/ai/inspection/detection` | `hn_interfaces/msg/InspectionDetection` | AICV 점검 모델 → SW 이벤트점검관리. frame `pair360_map` | SW 계약 IF-17 | **이 패키지**(제안) |
| `/ai/map/register` (service) | `hn_interfaces/srv/RegisterMap` | AICV → SW 지도관리 | SW 계약 IF-24 | **이 패키지**(제안) |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 관제 앱 → 위치추정. `STATUS_LOST` 뒤 새 초기 위치 | SW 계약 IF-09 | 표준 |
| `/sw/device/joint_states` | `sensor_msgs/msg/JointState` | SW 장치연동 → 로봇상태관리, 보행 정책 | SW 계약 IF-08, 23 | 표준 |
| `/sw/device/imu` | `sensor_msgs/msg/Imu` | SW 장치연동 → 로봇상태관리, 보행 정책 | SW 계약 IF-08, 23 | 표준 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Nav2 map server가 AICV 지도 파일로 냅니다 | SW 계약 IF-14 | 표준 |
| `/navigate_to_pose` 또는 `/follow_waypoints` (action) | `nav2_msgs/action/NavigateToPose`, `FollowWaypoints` | SW 임무경로관리 → Nav2(SW 제안, AICV 계획은 앱 → Nav2라 합의 필요) | SW 계약 IF-15 | 표준 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 시뮬레이터만 냅니다(시뮬레이션 시간, 50 Hz) | 시뮬레이터 | 표준 |

- "SW 계약" 행은 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)의 토픽·서비스 표(2026-12-17)에서 AICV가 내거나 받는 것을 옮긴 것입니다. QoS 프로필(CONTROL, EVENT 등), 주기, 끊김 판단 시간은 그 문서가 정하고 여기에는 옮기지 않습니다.
- 새로 정의한 토픽·서비스·action 이름의 앞머리는 내는 팀(서비스·action은 부르는 쪽)을 나타냅니다. `/sw/`는 SW 모듈·관제 앱, `/ai/`는 AICV입니다([ADR-0007](../../docs/decisions/0007-merge-sw-interfaces.md) Proposed, 2026-12-17에 `/hn/`에서 바꿈). 이미 쓰는 AICV 토픽(`/localization/*`, `/locomotion/status`, `/sim/*`)과 표준 이름은 그대로입니다. `/ai/` 3개(`/ai/policy/joint_targets`, `/ai/inspection/detection`, `/ai/map/register`)는 SW 제안이라 AICV가 정하면 바뀔 수 있습니다.
- S-005의 LIO 어댑터(FAST-LIO2 또는 LiDAR-only)는 교체할 수 있고, 위 고정 토픽만 구독하는 것이 약속입니다. 시뮬레이터도 같은 토픽을 내면 같은 대시보드와 Nav2를 실기와 시뮬레이터에서 그대로 쓸 수 있습니다(계획 중, 아직 구현하지 않았습니다).
- 세 시뮬레이터가 지금 내는 것은 `/locomotion/status`와 `/clock`(시뮬레이션 시간, 정책 주기 50 Hz)이고, 고장 주입 서비스 `/sim/inject_fault`를 엽니다(`tools/demo/run_route.sh`로 띄우면 기본으로 켜짐). S-005 토픽을 내는 쪽은 S-006의 MuJoCo kinematic SIM(PR #24)입니다.

## SW 정의

SW 모듈(임무경로관리, 제어권명령관리, 안전 위협 관리, 로봇상태관리, 장치연동, 지도관리, 이벤트점검관리, 실행환경기록관리)과 관제 앱이 주고받는 정의입니다. 2026-11-22에 `hn_sw_msgs` 패키지로 만들었고, 2026-12-17에 이 패키지로 합쳤습니다([ADR-0007](../../docs/decisions/0007-merge-sw-interfaces.md), Proposed). 필드, 상수, 번호는 합칠 때 바꾸지 않았습니다. 기준 문서는 SW팀 인터페이스 명세(노션, IF-01~IF-27)의 3.5절 "주요 메시지"와 5절 계약 표이고, 누가 내고 받는지, QoS, 끊김 판단 시간, 모드 전환, 사유 코드는 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)에 있습니다.

| 구분 | 이름 | 토픽·서비스 | IF |
| --- | --- | --- | --- |
| 공통 값 | `Validity`, `ControlMode`, `CommandStatus`, `RunTarget`, `Reason` | 다른 메시지의 필드 | 명세 3.1, 3.3 |
| 임무·경로 | `Waypoint`, `Route`, `MissionStatus` | `/sw/mission/status` | 01 |
| | `WaypointEvent`, `TargetResult` | `/sw/mission/waypoint_event`, `/sw/inspection/target_result` | 16 |
| | srv `SubmitRoute`, `ApproveRoute` | `/sw/mission/submit_route`, `/sw/mission/approve_route` | 01 |
| | action `ExecuteMission` | `/sw/control/execute_mission` | 03 |
| 제어권 | `TeleopCmd`, `ControlState` | `/sw/control/teleop`, `/sw/control/state` | 02 |
| | `AppHeartbeat` | `/sw/app/heartbeat` | 02 (R-16) |
| | srv `RequestMode` | `/sw/control/request_mode` | 02 |
| | `SelectedSafeCmd` (명세의 `SelectedCmd`) | `/sw/control/cmd_vel_selected` | 04 |
| 안전 | `Hazard`, `HazardState` | `/sw/safety/hazard` | 05, 06 |
| | `SafetyVerdict` | `/sw/safety/verdict` | 04 |
| | `JointCommand` (관절 목표는 `JointTargets` 칸) | `/sw/safety/joint_cmd` | 21 |
| 상태·장치 | `RobotState` | `/sw/state/robot` | 10, 11, 22 |
| | `DeviceFault` | `/sw/device/fault` | 07 |
| 지도 | `MapInfo` | `/sw/map/info` | 13, 14 |
| 이벤트·기록 | `Event`, srv `AckEvent` | `/sw/event/stream`, `/sw/event/ack` | 18 |
| | srv `QueryRecord` | `/sw/record/query` | 19 |

관절·IMU·배터리는 표준 `sensor_msgs/JointState`, `Imu`, `BatteryState`를 씁니다(명세 3.5). 안전 위협 관리가 보행 정책에 넘기는 속도 명령은 AICV 인터페이스대로 표준 `/cmd_vel`(`geometry_msgs/Twist`)이라 여기에 정의하지 않습니다(IF-20). 장치 진단(`/sw/device/health`, IF-08)은 표준 `diagnostic_msgs/DiagnosticArray`를 씁니다.

### SW 정의 규칙

- **기본값은 안전한 쪽입니다.** ROS 메시지는 채우지 않은 숫자 필드가 0, bool이 false입니다. 그래서 0을 `Validity.UNAVAILABLE`, `RunTarget.MOCK`, `CommandStatus.NONE`, `JointCommand.MODE_DAMP`, `TargetResult.UNVISITED`, `InspectionDetection.UNKNOWN`으로 두었습니다. 명세의 enum 순서와 다르고, `CommandStatus.NONE`은 명세에 없던 값입니다. `RobotState.localization_status`의 0은 AICV 번호 그대로 `LocalizationStatus.STATUS_ACQUIRING`(아직 위치 못 잡음)입니다. [`test/test_sw_contract.py`](test/test_sw_contract.py)가 이 기본값을 확인합니다(`InspectionDetection`은 [`test/test_contract.py`](test/test_contract.py)).
- **관절은 이름으로 짝을 맞춥니다.** `JointTargets`는 `name` 배열을 함께 싣고, `JointCommand`는 이것을 `targets` 칸에 그대로 싣습니다. 정책(`policies/urdf_v1/policy_io.yaml`)은 hip×4 → thigh×4 → calf×4 순서이고 명세는 다리별 순서라서, 숫자 순서를 가정하지 않습니다.
- 모르는 실수 값은 `NaN`, 사유는 `Reason`(코드 + 화면 문장)으로 보냅니다(명세 3.1). 코드 목록은 [사유 코드](../../docs/interfaces/sw-contract.md#사유-코드)에 있습니다.
- 번호와 필드를 바꾸는 규칙은 아래 [규칙](#규칙)과 같습니다.

### AICV·Nav2와 맞춘 것

2026-12-17 기준입니다(토픽 앞머리는 2026-12-17에 바꿈). AICV 정의(`main`, PR #32), [ADR-0004](../../docs/decisions/0004-locomotion-status-topic.md), [ADR-0006](../../docs/decisions/0006-pair360-map-frame.md)과 `feat/localization-status-fields` README의 "Nav2 연결(계획)"을 기준으로 맞췄습니다. AICV가 정한 토픽 이름, 타입, 번호는 SW가 다시 정의하거나 이름을 바꾸지 않고 그대로 받습니다. Nav2 쪽은 모두 표준 타입이라 새 정의를 두지 않습니다.

| 항목 | 정한 것 |
| --- | --- |
| 토픽 이름 | SW가 내는 새 토픽에는 `/sw/`, AICV가 내는 SW 제안 토픽에는 `/ai/`를 붙입니다(`/ai/policy/joint_targets`, `/ai/inspection/detection`, `/ai/map/register`, 최종 이름은 AICV가 정함, [ADR-0007](../../docs/decisions/0007-merge-sw-interfaces.md)). AICV·Nav2 토픽(`/localization/*`, `/locomotion/status`, `/cmd_vel`, `/map` 등)은 원래 이름 그대로 씁니다. 예외는 Nav2 속도 출력 하나로, `/cmd_vel`을 안전 위협 관리만 내도록 `/cmd_vel_nav`로 remap합니다(아래 속도 명령, AICV 합의 필요) |
| 좌표 이름 | 지도 프레임은 `pair360_map`([ADR-0006](../../docs/decisions/0006-pair360-map-frame.md) Proposed), 몸체 프레임은 `trunk`. 명세의 `map`, `base_link`에 해당합니다 |
| 위치추정 신뢰도 (IF-09) | 숫자 점수 대신 AICV `LocalizationStatus.status`를 `RobotState.localization_status`(`uint8`)로 그대로 옮기고, 값은 `LocalizationStatus.STATUS_*` 상수로 읽습니다. `STATUS_TRACKING`이 아니면 `pose_validity`를 VALID가 아니게 둡니다. 타입을 통째로 넣지 않은 것은 `feat/localization-status-fields`가 필드를 더해도 `RobotState` 형식이 바뀌지 않게 하려는 것입니다. `fitness` 기준값은 AICV 실험값이라 SW에서 정하지 않습니다([계약 문서](../../docs/interfaces/sw-contract.md)와 같음) |
| 위험 종류 이름 | AICV 상태와 대응하는 `Hazard.TYPE_*`는 이름을 그쪽 상수에 맞췄습니다: `TYPE_TILTING`(`LocomotionStatus.CODE_TILTING`), `TYPE_FALLEN`(`CODE_FALLEN`), `TYPE_STALE_INPUT`(`CODE_STALE_INPUT` 외), `TYPE_LOCALIZATION_LOST`(`LocalizationStatus.STATUS_LOST`, `STATUS_DEGRADED`). 번호는 SW 번호 그대로이고 AICV 번호와 같지 않습니다. 1:1이 아닌 대응은 [`Hazard.msg`](msg/Hazard.msg) 주석에 적었습니다 |
| 속도 명령 | 보행 정책은 AICV 표대로 표준 `/cmd_vel`(`Twist`)을 받습니다. `/cmd_vel`은 안전 위협 관리 하나만 냅니다. Nav2 속도 출력은 `/cmd_vel_nav`로 remap해 제어권명령관리가 Teleop 입력과 함께 받고, 고른 명령(`SelectedSafeCmd`)을 안전 위협 관리에 넘깁니다. 보행 정책 쪽 이름과 타입은 바꾸지 않습니다 |
| 경로 추종 (IF-15) | 앱은 Nav2에 직접 목표를 주지 않고, `SubmitRoute`·`ApproveRoute`로 임무경로관리에 승인받은 뒤 임무경로관리가 Nav2 표준 action(`NavigateToPose` 또는 `FollowWaypoints`)을 부릅니다. AICV 표의 "앱 → Nav2"와 다르므로 합의가 필요합니다 |
| 2D 지도 | `/map`(표준 `OccupancyGrid`)은 Nav2 map server가 AICV 지도 파일로 냅니다. 지도관리는 `/map`을 내지 않고 앱 표시용 `MapInfo`만 냅니다 |
| 재위치추정 (R-13) | 앱 → 위치추정 표준 `/initialpose`(`PoseWithCovarianceStamped`) |
| SIM 전용 기능 | `/sim/inject_fault`(`hn_interfaces/srv/InjectFault`, clear·reset 포함)는 AICV 검증용입니다. SW 노드는 쓰지 않고, SW 통합 시험 스크립트에서 위험 상황을 만들 때만 부릅니다([계약 문서](../../docs/interfaces/sw-contract.md#sim과-실기)) |

## 규칙

- 번호(enum 상수)는 한 번 정하면 바꾸거나 다른 뜻으로 재사용하지 않습니다. 앱이 번호로 분기하기 때문입니다.
- 필드나 상수를 바꾸면 발행하는 쪽과 구독하는 쪽이 같은 정의로 다시 빌드해야 합니다. ADR을 거쳐 바꿉니다.
- 새 항목은 `CMakeLists.txt`의 `rosidl_generate_interfaces`에 추가하고, 단위와 좌표, QoS를 메시지 파일 머리 주석에 적습니다.
- 번호가 바뀌지 않는지는 [`test/test_contract.py`](test/test_contract.py)(AICV 정의)와 [`test/test_sw_contract.py`](test/test_sw_contract.py)(SW 정의)가 확인합니다. 번호를 일부러 바꾸거나 더할 때는 이 표를 같이 고치고 ADR을 거칩니다. 쓰는 쪽 코드와 어긋나지 않는지는 쓰는 쪽의 시험이 확인합니다(예: `ros_pkgs/hn_robot_state/test/test_ros_node.py`).

## 빌드

저장소 최상위에서 컨테이너로 한 번 빌드합니다. `hn:sim` 기본 환경의 `VIRTUAL_ENV`(Isaac Lab venv)에는 `empy`가 없어서 해제하고 빌드합니다. 결과는 named volume에 쌓이고 `hn`으로 연 모든 프로세스가 자동으로 씁니다([docker/README.md](../../docker/README.md#ros-패키지-빌드-colcon)).

```bash
./docker/hn sim bash -c 'unset VIRTUAL_ENV && colcon build --base-paths ros_pkgs'
./docker/hn sim ros2 interface show hn_interfaces/msg/LocomotionStatus
./docker/hn sim bash -c 'cd /workspace/hypernova && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /opt/hn-venv/bin/python -m pytest -p no:cacheprovider ros_pkgs/hn_interfaces/test -q'
```

2026-12-17 전에 빌드한 workspace(컨테이너 named volume 포함)에는 지운 `hn_sw_msgs`의 `build/`, `install/` 결과가 남습니다. colcon은 지운 패키지의 결과를 지우지 않으므로 `rm -rf build/hn_sw_msgs install/hn_sw_msgs`로 한 번 지우고 다시 빌드합니다.

호스트에 ROS 2 Jazzy를 설치해 빌드할 때는 Isaac venv나 저장소 `.venv`가 켜져 있으면 `empy`를 찾지 못하므로 끄고 빌드합니다.

## 알려진 미결정

- `LocalizationStatus`는 S-005 담당자가 정하기 전에 먼저 만든 제안입니다. 정의가 없던 `hn_interfaces/LocalizationStatus`를 S-006 대시보드가 가정으로 쓰고 있어서, 그 가정에 맞췄습니다. S-005 담당자가 판정 조건과 추가 필드를 정하면 바꿀 수 있고, 필드를 더하는 것은 LIO 어댑터가 발행하기 전에 정하는 편이 쌉니다. 대시보드의 상태 코드 필드 경로 기본값이 `status`라서 이 메시지는 설정을 바꾸지 않고 읽혀야 하지만, 대시보드로 직접 확인하지는 않았습니다.
- SW팀에 넘길 인터페이스의 전체 목록(토픽, 서비스, action)은 정해지지 않았습니다. 지금은 실제로 쓰는 것과 SW 계약에서 계획한 것만 둡니다. "SW 계약" 행과 [SW 정의](#sw-정의)는 모두 제안이고, 아직 아무도 발행하지 않습니다.
- `JointTargets`, `InspectionDetection`, `RegisterMap`은 SW팀이 먼저 정의해 옮긴 제안이고 AICV가 확인하지 않았습니다. 필드, 토픽 이름(`/ai/` 접두어 포함), 책임 범위를 AICV가 정합니다.

아래는 [SW 인터페이스 계약의 정하지 않은 것](../../docs/interfaces/sw-contract.md#정하지-않은-것) 중 AICV 담당이거나 AICV와 합의할 항목입니다(2026-12-16).

- Nav2 속도 출력을 `/cmd_vel_nav`로 remap하는 것. Nav2 설정은 AICV 담당이고, SW는 `/cmd_vel`을 안전 위협 관리만 내도록 제안했습니다.
- 앱의 경로 목표를 SW 임무경로관리(승인)를 거쳐 Nav2로 보내는 것(IF-15). AICV 계획은 앱 → Nav2입니다.
- 보행 정책 runner가 SIM에서도 `/cmd_vel`을 받게 하는 것. 지금 SIM의 경로 추종은 시뮬레이터 안에서 명령을 만들고 ROS로 받지 않습니다.
- `/odom`과 `odom` → `trunk` TF를 누가 낼지. SW 로봇상태관리는 위치를 `/localization/odometry`에서 받습니다.
- `/locomotion/status`의 stamp를 SIM에서 시뮬레이션 시간으로 할지(하네스의 `--stamp sim`).
- 점검 이상 유형 목록과 낮은 신뢰도 결과 처리(IF-17, `InspectionDetection.anomaly_type`).
- 지도 패키지 형식(IF-24, `RegisterMap.package_path`가 가리키는 폴더의 manifest).

### SW 정의의 미결정

- `Hazard.TYPE_*` 번호 목록은 초안입니다.
- `LocalizationStatus`의 `STATUS_ACQUIRING`, `STATUS_STALE_INPUT`, `STATUS_INPUT_TIMEOUT`을 어느 `Hazard.TYPE_*`로 옮길지는 정하지 않았습니다. 지금은 `pose_validity`가 VALID가 아니게 되어 Auto를 보류하는 것까지만 정했습니다.
- 위치추정 결과에 지도 버전이 없습니다(IF-09).
- 경로 보정(통행 불가 구간만 고치기, IF-15)의 양식은 AICV팀과 정할 항목이라 넣지 않았습니다.
- 모터 제어 경로(MCU 경유 여부)에 따라 `JointCommand` 필드가 바뀔 수 있습니다. `JointTargets`는 위 AICV 항목과 같습니다.
