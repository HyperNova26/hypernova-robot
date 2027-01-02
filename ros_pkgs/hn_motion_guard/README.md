<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# hn_motion_guard · M1 시뮬레이션 상태 감시

2026-12-30 · HYPER v1 한 대 · ROS 2 Jazzy · C++17 · [시뮬레이션 검증](./test/verify_sim.sh)

M1은 시뮬레이터가 보고한 상태를 읽고 **이동에 필요한 관측이 정상인지, 실제로 멈췄는지, 보류 사유가 무엇인지** 판정합니다.
운용 제어권을 부여하지 않습니다. `/cmd_vel`, 관절 명령, MCU 프레임을 보내는 경로가 없습니다.
ROS 상태 출력은 `/sim/guard/` 아래에만 둡니다. 실기와 같은 ROS 도메인에서 실행하지 마십시오.

## 통합 SIM에서 사용하는 별도 실행 파일

기본 빌드는 위의 읽기 전용 `guard_monitor`를 유지합니다.
[M5 SIM 시험](../hn_patrol/README.md)에서 `-DHN_BUILD_M5=ON`으로 빌드하면 `guard_nav`가 추가됩니다.
[M38 계약](../../docs/architecture/control-interfaces.md)에 따라 이 빌드의 감시기는 `GuardAssessment`도 발행합니다. 속도 판정기는 표시용 진단을 구독하지 않습니다.
이 프로세스는 M3의 제어권 판정을 사용해 승인한 주행·수동 명령 또는 0을 SimNav의 `/cmd_vel`로 보냅니다.
복구 명령은 격리합니다. 전용 localhost 도메인, 새 실행 ID, 예상한 발행자와 단일 SimNav 수신기가 필요합니다.
M7에서는 같은 수신기가 `/sim/m5/decision`도 구독해야 합니다. [수신기](../hn_patrol/hn_patrol/guarded_sim_nav.py)가 실행·세대·원본 만료와 속도를 함께 검사합니다.
MCU나 관절로 보내는 경로가 없습니다.

## 재현

저장소 루트에서 실행합니다. Linux, ROS 2 Jazzy와 colcon, ament의 gtest·pytest, Python 3.12, NumPy, PyYAML이 필요합니다.
ROS 도메인은 다른 노드가 사용하지 않는 번호를 선택합니다.

~~~bash
ROS_DOMAIN_ID=87 bash ros_pkgs/hn_motion_guard/test/verify_sim.sh
~~~

[검증 스크립트](./test/verify_sim.sh)는 [원격 main 44c6847](https://github.com/HyperNova26/hypernova-robot/tree/44c6847207db06d232d8eee19bccab473123f815)의
`hn_interfaces`, `hn_robot_state`, `route_walk`을 임시 디렉터리로 꺼냅니다. Git 이력이 없으면 [ZIP 안의 기준 파일을 검사](../../docs/architecture/simulation-guide.md#기준-코드)합니다.
현재 브랜치의 감시 노드를 함께 빌드하고 단위 시험, 격리된 ROS 그래프 시험, 기존 SimNav와 보행 상태 판정기를 사용하는 합성 궤적 시험을 수행합니다.
실행 브랜치와 인터페이스 원본을 수정하지 않습니다. 빌드 결과와 시험 기록은 첫 줄에 출력한 임시 경로에 남습니다.

### MuJoCo 물리 시험 포함

ROS를 실행하는 `python3`에서 MuJoCo와 수치 연산 의존성을 불러올 수 있어야 합니다.
체크포인트 변환에는 torch가 필요합니다. 별도 환경이면 `HN_ACTOR_PYTHON`에 해당 Python 실행 파일을 지정합니다.
스크립트는 의존성을 설치하지 않습니다.

~~~bash
ROS_DOMAIN_ID=87 bash ros_pkgs/hn_motion_guard/test/verify_sim.sh --physics
~~~

HYPER v1 URDF와 LiDAR 보행 정책 4999를 사용합니다. 기준 YAML의 SHA-256·구조를 확인한 뒤 임시 actor를 만듭니다.
합성 평지에서 각 시나리오를 12초씩 실행합니다. 5~6초에 정상 정지를 확인하고 고장 시나리오에서는 6초에 고장을 넣습니다.
JSONL에는 시뮬레이션 시각과 입력별 유효성, 속도, 판정과 보류 원인을 저장합니다.
종료 직후 발행기가 먼저 닫히면 마지막 시각 12초에서 입력 만료가 기록될 수 있습니다.

### 기존 시뮬레이터에 연결

검증 스크립트가 출력한 디렉터리의 `install/setup.bash`를 적용한 후 같은 전용 도메인에서 실행합니다.
다른 시뮬레이터나 시험 발행기가 같은 토픽을 동시에 쓰지 않도록 합니다.

~~~bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=87
ros2 run hn_motion_guard guard_monitor
~~~

`state_scenarios.py --ros --nav`만 실행하면 가상 MCU와 배터리 입력이 없어 이동 조건을 충족하지 않습니다.
자동 시험의 [SimDevices](./sim/sim_support.py)는 12축 정상 보고와 잔량 80%를 모의합니다. 실제 축 응답과 배터리 성능의 근거로 사용할 수 없습니다.

## 관측과 판정

[상태 모델](./src/model.cpp)은 ROS와 독립적입니다. [수신 어댑터](./src/monitor.cpp)는 시뮬레이션 측정 시각과 로컬 단조 시각을 따로 기록합니다.
측정 시각이 그대로인 heartbeat로 유효기간을 연장하지 않습니다. 서로 다른 DDS 큐 사이에서 최대 50 ms 앞선 측정은 허용합니다.
아래 기준은 SIM 시험값입니다. 측정 시간 또는 실제 수신 경과 시간이 한도에 도달하면 만료됩니다.

| 입력 | 유효 기한 | 확인 항목 |
| --- | --- | --- |
| `/clock` | 300 ms | 시각 진행 여부. 역행·정지 후 재시작 시 동적 관측과 정지 누적을 폐기합니다. |
| `/locomotion/status` | 300 ms | `sim_time_s`를 사용합니다. STANDING·WALKING과 정상 심각도만 통과합니다. |
| `/localization/status`, `/localization/odometry` | 각각 300 ms | TRACKING과 `pair360_map → mlx_lidar` 관측을 확인합니다. 센서 위치를 몸체 위치로 복사하지 않습니다. |
| `/tf_static`, `/tf` | 동적 TF 300 ms | 고정 `pair360_map → odom`, 동적 `odom → trunk`, 고정 `trunk → mlx_lidar`를 합성해 같은 시각의 센서 자세와 대조합니다. |
| `/odom` | 200 ms | 몸체 기준 수평 속력 0.02 m/s 미만, 회전 속력 0.05 rad/s 미만인 새 관측이 0.5초 연속 있어야 정지로 봅니다. |
| `/lidar/points`, `/lidar/obstacle_points` | 한 쌍 300 ms | 같은 시각의 원본과 장애물 점군을 수신 순서와 무관하게 묶습니다. 원본이 비면 거부합니다. 장애물 점군만 비어 있는 평지는 허용합니다. |
| `/sw/device/fault` | 300 ms | MCU 연결, HYPER 12축의 이름·중복·오류, 긴급 상태와 버튼을 확인합니다. |
| `/sw/device/battery` | 3 s | 배터리 존재와 잔량 0~1의 유효성을 확인합니다. 임무별 소비량·예비량 평가는 M5에서 수행합니다. |

기준 SimNav가 같은 상태에서 계산한 두 자세의 위치 또는 방향 차이가 1 mm 또는 1 mrad를 넘으면 `LOCALIZATION_MISMATCH`로 차단합니다.
수신 순서가 바뀌어도 측정 시각이 같은 두 값만 짝지으며, 300 ms 동안 새 쌍이 없으면 `POSE_PAIR_STALE`로 처리합니다.
이 오차는 같은 상태를 합성하는 SIM 전용 수치입니다. 실물 위치추정기의 허용 오차는 별도로 결정해야 합니다.

보행·장치·배터리·정적 TF는 reliable·transient local로 구독합니다. SimNav의 위치 상태는 volatile로 구독합니다.
센서 상태 판정과 정지 확인은 서로 독립적입니다. 예를 들어 쓰러져 정지한 기체는 `stop_confirmed=true`여도 이동 조건을 만족하지 않습니다.

| 50 Hz 출력 | 해석 |
| --- | --- |
| `/sim/guard/robot_state` · `hn_interfaces/RobotState` | SIM 표시, 지도상 몸체 자세, 몸체 속도, 위치 상태, 배터리와 모터 상태를 제공합니다. 이전 값이 남아 있어도 해당 유효성이 VALID일 때만 사용합니다. |
| `/sim/guard/diagnostics` · `diagnostic_msgs/DiagnosticArray` | 첫 상태의 `values`에 관측별 측정 시각(ns)·수신 경과(ms)·유효성, 판정 사유, 보류 최초 원인과 정지 여부를 담습니다. |
| `/sim/guard/assessment` · `hn_sim_interfaces/GuardAssessment` | 통합 빌드 전용입니다. SIM 시각, 단조 평가 시각, 자동·수동 자격, 정지 확인, 보류와 비상정지를 전달합니다. |

- `READY`와 `auto_eligible`·`teleop_eligible`은 M1의 공통 관측 조건만 표시합니다. 제어 세션·주행 허가·임무 승인·장애물 회피는 평가 범위 밖입니다. 출력 허가는 항상 꺼져 있습니다.
- 준비 후 입력이 끊기거나 위험이 감지되면 보류합니다. 기본 설정에서는 입력 복구와 정지 확인 후에도 `HELD`를 유지하고 `resume_eligible`만 켭니다.
- M42 시뮬레이션에서만 M5 통합 빌드의 `guard_monitor`에 익명 Unix 데이터그램 소켓을 `recovery_fd`로 상속할 수 있습니다. 부모는 독립 위치 검증과 관제 승인 후 `CHECK <assessed_steady_ms>`를 보냅니다. 모니터는 이번 보류 시작 이후 직접 발행한 정지·복구 가능 판정 중 100 ms 미만인 시각을 대조하고 현재 입력을 다시 평가합니다. 위치 추적 상실만 있었던 경우에 한해 보류 해제를 허용합니다. 복합 고장, 시간 역행, 비상정지는 이 경로로 해제할 수 없습니다. 이동 권한은 계속 꺼져 있습니다.
- `ESTOP`은 프로세스 생존 동안 유지합니다. 입력 유실과 버튼 복귀로 해제되지 않습니다. 실제 차단이나 정지를 버튼 값으로 추정하지 않습니다. 재기동 간 보류 이력 저장은 후속 단계입니다.

## 확인 결과

2026-12-30 · ROS 2 Jazzy, Cyclone DDS, MuJoCo 3.12.0, HYPER v1, GUI 없는 합성 평지. 아래 시각은 한 실행에서 관측한 SIM 시각이며 실기 지연 보장값으로 사용하지 않습니다.

| 시험 | 관측 결과 |
| --- | --- |
| C++ 단위 및 ROS 통합 | 순수 판정 16건과 ROS 통합 3건 통과. 시계 역행·동결, 재기동 직후의 과거 정상 보고 거부, 위치 유실, 점군과 축 누락, E-stop 유지와 구동 발행자 부재를 확인했습니다. |
| SimNav 합성 궤적 | 정지 → 이동 → 재정지 → 낙상 → 정상 자세 복구 후 보류를 확인했습니다. |
| MuJoCo 정상 | 1.16초에 STANDING, 4.04초에 실측 정지를 확인했습니다. |
| MuJoCo 입력 유실 | 6.28초에 보행 측정 만료를 감지했습니다. 9초에 입력이 돌아와도 HELD를 유지했습니다. |
| MuJoCo 주저앉음 | 6.34초에 FALLEN을 관측하고 이동 조건을 차단했습니다. |

실제 캠퍼스 지형의 Nav2 경로 추종, 구동기 정지 성능, 실물 비상정지 회로는 이 시험에 포함되지 않습니다.
M1 관측을 중단하려면 감시 노드를 종료합니다. 기존 보행·위치추정 노드의 설정과 제어 토픽은 그대로 유지됩니다.
