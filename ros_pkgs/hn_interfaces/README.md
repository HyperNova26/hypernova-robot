<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# hn_interfaces

2026-11-19 기준이고, 2026-12-16에 SW팀이 먼저 정의한 인터페이스 3개(message 2, service 1)를 [`hn_sw_msgs`](../hn_sw_msgs/)에서 옮겨 왔습니다. 로봇과 SW팀 앱이 주고받는 ROS 2 message, service, action과 시뮬레이터 시험용 service의 **정의만** 둡니다. 코드는 없습니다. 통신은 Fast DDS를 쓰기로 SW팀과 정했습니다(2026-11-18, `docker/fastdds.xml`).

## 들어 있는 것

이 패키지가 정의하는 메시지입니다.

| 종류 | 이름 | 토픽 | 상태 | 기준 문서 |
| --- | --- | --- | --- | --- |
| message | [`LocalizationStatus`](msg/LocalizationStatus.msg) | `/localization/status` | 제안(2026-11-19). 번호는 S-005 표를 따랐고 필드는 대시보드가 가정한 `header` + `uint8 status`뿐입니다. 아직 아무도 발행하지 않습니다 | S-005 |
| message | [`LocomotionStatus`](msg/LocomotionStatus.msg) | `/locomotion/status` | 제안(ADR-0004 Proposed). 시뮬레이터에서 발행을 확인했습니다 | [인터페이스 문서](../../docs/interfaces/locomotion-status.md), [ADR-0004](../../docs/decisions/0004-locomotion-status-topic.md) |
| service | [`InjectFault`](srv/InjectFault.srv) | `/sim/inject_fault` | 시험용(2026-11-19). 시뮬레이터 하네스만 제공하고 실기에는 없습니다. SW팀 앱이 쓰는 인터페이스가 아닙니다 | [인터페이스 문서의 직접 실행해 보기](../../docs/interfaces/locomotion-status.md#직접-실행해-보기) |
| message | [`JointTargets`](msg/JointTargets.msg) | `/hn/policy/joint_targets` | 제안: SW가 먼저 정의해 옮김, AICV 확인 전(2026-12-16). 보행 정책(AICV) → 안전 위협 관리. 안전 검사를 거친 명령은 `hn_sw_msgs/JointCommand.targets`로 장치연동에 갑니다 | [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md) (IF-20) |
| message | [`InspectionDetection`](msg/InspectionDetection.msg) | `/hn/inspection/detection` | 제안: SW가 먼저 정의해 옮김, AICV 확인 전(2026-12-16). AICV 점검 모델 → 이벤트점검관리 | [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md) (IF-17) |
| service | [`RegisterMap`](srv/RegisterMap.srv) | `/hn/map/register` | 제안: SW가 먼저 정의해 옮김, AICV 확인 전(2026-12-16). AICV → 지도관리. 응답의 사유는 `hn_sw_msgs/Reason` 대신 `reason_code`, `reason_message` 두 칸입니다(이 패키지는 `hn_sw_msgs`에 의존하지 않음) | [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md) (IF-24) |

## 고정 토픽 목록

로봇과 SW팀 앱·대시보드가 주고받는 토픽을 한곳에 모은 표입니다. 표준 인터페이스가 있는 것(`cmd_vel`, `odom`, `map`, Nav2의 action 등)은 새로 정의하지 않고 표준 타입을 씁니다. S-005 행은 S-005 인터페이스 그림(`localization-dashboard-interface`)과 PR #24 대시보드 README의 표를 옮긴 것입니다.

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
| `/hn/policy/joint_targets` | `hn_interfaces/msg/JointTargets` | 보행 정책 → SW 안전 위협 관리. 배열은 `name`과 같은 순서 | SW 계약 IF-20 | **이 패키지**(제안) |
| `/hn/inspection/detection` | `hn_interfaces/msg/InspectionDetection` | AICV 점검 모델 → SW 이벤트점검관리. frame `pair360_map` | SW 계약 IF-17 | **이 패키지**(제안) |
| `/hn/map/register` (service) | `hn_interfaces/srv/RegisterMap` | AICV → SW 지도관리 | SW 계약 IF-24 | **이 패키지**(제안) |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 관제 앱 → 위치추정. `STATUS_LOST` 뒤 새 초기 위치 | SW 계약 IF-09 | 표준 |
| `/hn/device/joint_states` | `sensor_msgs/msg/JointState` | SW 장치연동 → 로봇상태관리, 보행 정책 | SW 계약 IF-08, 23 | 표준 |
| `/hn/device/imu` | `sensor_msgs/msg/Imu` | SW 장치연동 → 로봇상태관리, 보행 정책 | SW 계약 IF-08, 23 | 표준 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Nav2 map server가 AICV 지도 파일로 냅니다 | SW 계약 IF-14 | 표준 |
| `/navigate_to_pose` 또는 `/follow_waypoints` (action) | `nav2_msgs/action/NavigateToPose`, `FollowWaypoints` | SW 임무경로관리 → Nav2(SW 제안, AICV 계획은 앱 → Nav2라 합의 필요) | SW 계약 IF-15 | 표준 |
| `/clock` | `rosgraph_msgs/msg/Clock` | 시뮬레이터만 냅니다(시뮬레이션 시간, 50 Hz) | 시뮬레이터 | 표준 |

- "SW 계약" 행은 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)의 토픽·서비스 표(2026-12-16)에서 AICV가 내거나 받는 것을 옮긴 것입니다. QoS 프로필(CONTROL, EVENT 등), 주기, 끊김 판단 시간은 그 문서가 정하고 여기에는 옮기지 않습니다.
- `/hn/`이 붙은 이름은 SW 토픽 규칙에서 온 것입니다. AICV가 내는 토픽(`/hn/policy/joint_targets`, `/hn/inspection/detection`)과 AICV가 부르는 서비스(`/hn/map/register`)의 이름은 AICV가 정하면 바뀔 수 있습니다.
- S-005의 LIO 어댑터(FAST-LIO2 또는 LiDAR-only)는 교체할 수 있고, 위 고정 토픽만 구독하는 것이 약속입니다. 시뮬레이터도 같은 토픽을 내면 같은 대시보드와 Nav2를 실기와 시뮬레이터에서 그대로 쓸 수 있습니다(계획 중, 아직 구현하지 않았습니다).
- 세 시뮬레이터가 지금 내는 것은 `/locomotion/status`와 `/clock`(시뮬레이션 시간, 정책 주기 50 Hz)이고, 고장 주입 서비스 `/sim/inject_fault`를 엽니다(`tools/demo/run_route.sh`로 띄우면 기본으로 켜짐). S-005 토픽을 내는 쪽은 S-006의 MuJoCo kinematic SIM(PR #24)입니다.

## 규칙

- 번호(enum 상수)는 한 번 정하면 바꾸거나 다른 뜻으로 재사용하지 않습니다. 앱이 번호로 분기하기 때문입니다.
- 필드나 상수를 바꾸면 발행하는 쪽과 구독하는 쪽이 같은 정의로 다시 빌드해야 합니다. ADR을 거쳐 바꿉니다.
- 새 항목은 `CMakeLists.txt`의 `rosidl_generate_interfaces`에 추가하고, 단위와 좌표, QoS를 메시지 파일 머리 주석에 적습니다.
- 번호가 바뀌지 않는지는 [`test/test_contract.py`](test/test_contract.py)가 확인합니다. 번호를 일부러 바꾸거나 더할 때는 이 표를 같이 고치고 ADR을 거칩니다. 쓰는 쪽 코드와 어긋나지 않는지는 쓰는 쪽의 시험이 확인합니다(예: `ros_pkgs/hn_robot_state/test/test_ros_node.py`).

## 빌드

저장소 최상위에서 컨테이너로 한 번 빌드합니다. `hn:sim` 기본 환경의 `VIRTUAL_ENV`(Isaac Lab venv)에는 `empy`가 없어서 해제하고 빌드합니다. 결과는 named volume에 쌓이고 `hn`으로 연 모든 프로세스가 자동으로 씁니다([docker/README.md](../../docker/README.md#ros-패키지-빌드-colcon)).

```bash
./docker/hn sim bash -c 'unset VIRTUAL_ENV && colcon build --base-paths ros_pkgs'
./docker/hn sim ros2 interface show hn_interfaces/msg/LocomotionStatus
```

## 알려진 미결정

- `LocalizationStatus`는 S-005 담당자가 정하기 전에 먼저 만든 제안입니다. 정의가 없던 `hn_interfaces/LocalizationStatus`를 S-006 대시보드가 가정으로 쓰고 있어서, 그 가정에 맞췄습니다. S-005 담당자가 판정 조건과 추가 필드를 정하면 바꿀 수 있고, 필드를 더하는 것은 LIO 어댑터가 발행하기 전에 정하는 편이 쌉니다. 대시보드의 상태 코드 필드 경로 기본값이 `status`라서 이 메시지는 설정을 바꾸지 않고 읽혀야 하지만, 대시보드로 직접 확인하지는 않았습니다.
- SW팀에 넘길 인터페이스의 전체 목록(토픽, 서비스, action)은 정해지지 않았습니다. 지금은 위 표처럼 실제로 쓰는 것과 SW 계약에서 계획한 것("SW 계약" 행, 아직 아무도 발행하지 않음)만 둡니다.
- `JointTargets`, `InspectionDetection`, `RegisterMap`은 SW팀이 먼저 정의해 옮긴 제안이고 AICV가 확인하지 않았습니다. 필드, 토픽 이름(`/hn/` 접두어 포함), 책임 범위를 AICV가 정합니다.

아래는 [SW 인터페이스 계약의 정하지 않은 것](../../docs/interfaces/sw-contract.md#정하지-않은-것) 중 AICV 담당이거나 AICV와 합의할 항목입니다(2026-12-16).

- Nav2 속도 출력을 `/cmd_vel_nav`로 remap하는 것. Nav2 설정은 AICV 담당이고, SW는 `/cmd_vel`을 안전 위협 관리만 내도록 제안했습니다.
- 앱의 경로 목표를 SW 임무경로관리(승인)를 거쳐 Nav2로 보내는 것(IF-15). AICV 계획은 앱 → Nav2입니다.
- 보행 정책 runner가 SIM에서도 `/cmd_vel`을 받게 하는 것. 지금 SIM의 경로 추종은 시뮬레이터 안에서 명령을 만들고 ROS로 받지 않습니다.
- `/odom`과 `odom` → `trunk` TF를 누가 낼지. SW 로봇상태관리는 위치를 `/localization/odometry`에서 받습니다.
- `/locomotion/status`의 stamp를 SIM에서 시뮬레이션 시간으로 할지(하네스의 `--stamp sim`).
- 점검 이상 유형 목록과 낮은 신뢰도 결과 처리(IF-17, `InspectionDetection.anomaly_type`).
- 지도 패키지 형식(IF-24, `RegisterMap.package_path`가 가리키는 폴더의 manifest).
