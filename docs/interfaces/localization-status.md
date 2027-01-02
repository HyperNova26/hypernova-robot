# 위치추정 상태 토픽 인터페이스 (`/localization/status`)

2026-12-17 기준 초안입니다. 상태는 `main`의 [`hn_interfaces/msg/LocalizationStatus`](../../ros_pkgs/hn_interfaces/msg/LocalizationStatus.msg)(PR #32, `header` + `uint8 status`)로 `/localization/status`에 내고, 판정 사유와 주기 같은 진단 값은 표준 `/diagnostics`(`diagnostic_msgs/DiagnosticArray`)에 따로 냅니다. 2026-11-28부터 2026-12-17까지는 `hn_interfaces`가 `main`에 없어서 `/localization/status` 자체를 `DiagnosticArray`로 냈습니다. 메시지 정의는 S-005 담당이 정하기 전의 제안이고, 판정 조건도 위치추정 담당과 다시 정합니다.

## 무엇을 하는가

위치추정 결과(`nav_msgs/Odometry`)가 **제대로 나오고 있는지**를 상태 하나로 요약합니다.

- 위치추정 알고리즘(Super-LIO, FAST-LIO2, 시뮬레이터 정답 위치, 실기)과 상관없이 같은 노드가 붙습니다. Odometry만 보기 때문입니다.
- **지도 기준 정확도는 판정하지 않습니다.** 기준 지도와 맞춰 보는 모듈이 아직 없어서, `TRACKING`은 "위치가 끊기지 않고 튀지 않는다"는 뜻이지 "지도 위 위치가 맞다"는 뜻이 아닙니다.
- 구현은 `ros_pkgs/operator/localization_dashboard/adapters/localization_status.py`입니다. 판정 로직(`Judge`)은 ROS 없이 쓸 수 있게 분리했습니다. 노드는 `hn_interfaces`가 빌드되어 source된 환경에서 돕니다([빌드](../../ros_pkgs/hn_interfaces/README.md#빌드)).

## 한눈에 보기

| 항목 | 값 |
| --- | --- |
| 상태 토픽 | `/localization/status` (`--topic`) |
| 상태 타입 | `hn_interfaces/msg/LocalizationStatus` |
| 상태 QoS | reliable, transient_local, KEEP_LAST, depth 1 |
| 진단 토픽 | `/diagnostics` (`--diagnostics`, `''`이면 내지 않음) |
| 진단 타입 | `diagnostic_msgs/msg/DiagnosticArray`, 이 노드의 항목은 1개(`status[0].name` = `localization/state`) |
| 진단 QoS | 기본값(reliable, volatile, KEEP_LAST, depth 10). 여러 노드가 같이 쓰는 토픽이라 transient_local을 쓰지 않습니다 |
| 발행 시점 | 두 토픽 모두 상태가 바뀌면 즉시, 그 밖에는 5 Hz heartbeat. 같은 순간에 상태, 진단 순서로 냅니다 |
| 진단 `hardware_id` | 기본 `hn_v1_hyper` (`--robot-id`) |
| 입력 | `--odom`(기본 `/localization/odometry`), 선택 `--scan`(예: `/lidar/points`) |

## 상태 코드

위에서부터 먼저 맞는 조건이 적용됩니다.

`status`는 `LocalizationStatus.STATUS_<이름>` 상수 값입니다. 판정기 번호와 상수 값이 같은지는 노드가 시작할 때와 `tests/check_localization_status.py`가 확인합니다. `level`은 진단 항목의 값입니다.

| `status` | 이름 | `level` | `reason` | 조건 (기본값) |
| --- | --- | --- | --- | --- |
| 5 | `INPUT_TIMEOUT` | ERROR (2) | `no_odom` | Odometry가 한 번 이상 들어온 뒤 wall 시간 1.0 s 넘게 끊김 (`--timeout`) |
| 4 | `STALE_INPUT` | STALE (3) | `no_scan` | `--scan`을 준 경우, LiDAR가 1.0 s 넘게 끊김 (Odometry는 들어오는데 입력 센서가 멈춤) |
| 3 | `LOST` | ERROR (2) | `jump`, `non_finite` | 0.05 s 이상 떨어진 두 자세 사이 속도가 5 m/s 초과(`--max-speed`, `--min-dt`)이거나 자세에 NaN·Inf가 있음. 2 s 유지(`--hold`) |
| 0 | `ACQUIRING` | WARN (1) | `waiting_odom`, `warming_up` | 아직 Odometry가 없거나, 첫 Odometry 뒤 2 s(메시지 시간)가 안 지남 |
| 2 | `DEGRADED` | WARN (1) | `low_rate` | 최근 2 s(메시지 시간) Odometry 주기가 5 Hz 미만 (`--min-rate`, `--window`) |
| 1 | `TRACKING` | OK (0) | `ok` | 위 조건에 모두 해당하지 않음 |

- 5 m/s는 사람이 들고 걷거나 4족 로봇이 걷는 속도(약 0.5~1.5 m/s)보다 충분히 큰 값입니다. 차량에 실으면 올려야 합니다.
- 메시지 시간이 거꾸로 가면(bag을 처음부터 다시 재생) 판정기를 초기화합니다.
- 공분산은 쓰지 않습니다. Super-LIO와 지금 어댑터는 공분산을 유효한 값으로 채우지 않습니다.

## 메시지 필드

### `/localization/status` (`LocalizationStatus`)

| 필드 | 설명 |
| --- | --- |
| `header.stamp` | 마지막 Odometry의 `header.stamp`(시뮬레이션·bag·로봇 시간). 대시보드는 이 값으로 Logger 행과 맞춥니다. Odometry를 아직 받지 못했으면 발행 시각(시스템 시간) |
| `header.frame_id` | 마지막 Odometry의 `header.frame_id`(보통 `pair360_map`). Odometry를 받기 전에는 빈 문자열 |
| `status` | 위 상태 표의 번호 |

`status`는 Odometry가 멈춰도 바뀌어야 하므로(`INPUT_TIMEOUT`) 노드는 `use_sim_time=False`로 돌고, 판정과 heartbeat는 wall 시간으로 합니다. Odometry가 멈추면 `header.stamp`는 마지막 Odometry 시각에 머뭅니다.

### `/diagnostics`의 `localization/state` 항목

`values`는 문자열 key-value이고, 값이 없으면 key를 생략합니다. 2026-12-17 전 `/localization/status`에 담던 값과 같습니다. 배열의 `header.stamp`는 발행 시각(시스템 시간)입니다.

| key | 단위 | 설명 |
| --- | --- | --- |
| `code`, `state`, `reason` | - | 위 표. `code`는 같은 순간 `/localization/status`의 `status`와 같습니다 |
| `since_s` | s | 이 상태가 시작된 뒤 지난 wall 시간 |
| `sim_t` | s | 마지막 Odometry의 `header.stamp`. 같은 순간 `/localization/status`의 `header.stamp`와 같습니다 |
| `age_s` | s | 마지막 Odometry를 받은 뒤 지난 wall 시간 |
| `rate_hz` | Hz | 최근 2 s Odometry 주기(메시지 시간 기준) |
| `speed_mps` | m/s | 마지막으로 잰 이동 속도 |
| `source` | - | 판정한 Odometry 토픽 |

대시보드는 상태를 `/localization/status`에서 읽고, `/diagnostics`에서 `localization/state` 항목을 찾아 `code`가 같고 `sim_t`가 상태의 `header.stamp`와 맞으면 `reason`, `rate_hz`를 함께 보여 줍니다. `/diagnostics`가 없어도 상태는 표시됩니다.

## 실행

```bash
/opt/hn-venv/bin/python adapters/localization_status.py --odom /localization/odometry --scan /lidar/points
```

`hn_interfaces`를 빌드해 source한 셸에서 실행합니다. `replay/run_bag_superlio.sh`(즉 `replay/run-demo.sh bag`)는 저장소의 `ros_pkgs/hn_interfaces`를 컨테이너에 읽기 전용으로 붙여 처음 한 번(정의가 바뀌면 다시) 빌드하고 source한 뒤 이 노드와 `foxglove_bridge`를 띄웁니다. 빌드 결과는 Docker volume `hn-dashboard-interfaces`에 남습니다. 시뮬레이터나 실기에서는 위치추정 노드 옆에서 같은 명령을 실행합니다.

## 시험 결과

2026-11-28 결과는 `/localization/status`를 `DiagnosticArray`로 내던 때의 것입니다. 판정 로직은 그 뒤 바꾸지 않았습니다.

| 시험 | 결과 |
| --- | --- |
| 출력 형식 (2026-12-17, WSL2 Ubuntu 24.04 호스트 ROS 2 Jazzy, `hn_interfaces`를 colcon으로 빌드, 합성 Odometry 10 Hz 5 s) | `/localization/status`는 `hn_interfaces/msg/LocalizationStatus` 하나만, reliable + transient_local. `header.stamp`·`frame_id`는 Odometry 값(`pair360_map`). `ACQUIRING` → `TRACKING` → Odometry가 멈추자 `INPUT_TIMEOUT`(`header.stamp`는 마지막 Odometry 시각). `/diagnostics`는 volatile이고 `localization/state` 항목에 기존 key가 모두 있음. 11-15 bag, Super-LIO, `foxglove_bridge`, 대시보드 화면으로는 다시 확인하지 못함 |
| 판정 로직 (2026-12-17, `tests/check_localization_status.py`, ROS 없음) | 6개 상태와 1 ms 간격 두 자세가 `LOST`가 아닌 것, 판정기 번호와 `LocalizationStatus.msg`의 `STATUS_*` 값이 같은 것 |
| 판정 로직 (ROS 모듈을 대신한 Windows Python) | 6개 상태가 모두 기대대로 나옴. 1 ms 간격 두 자세(2 cm)는 `LOST`가 아님 |
| 11-15 bag + Super-LIO (WSL2, `hn:ros-2026.10.1-local-superlio`, 1배속 전체) | `ACQUIRING(waiting_odom)` → `ACQUIRING(warming_up)` → `TRACKING(ok)`, 10.0 Hz. 재생 중 한 번 Odometry·LiDAR가 함께 1 s 넘게 멈춰 `INPUT_TIMEOUT` → `STALE_INPUT` → `TRACKING`이 0.2 s 안에 지나감(원인 미확인, 재생 쪽 지연으로 추정). bag이 끝나면 `INPUT_TIMEOUT`. 대시보드에 `TRACKING · CODE 1`, 끝에 `INPUT_TIMEOUT` 표시 |
| 수정 전 오탐 | 첫 판정식(바로 앞 자세와 비교)은 1 ms 간격 자세 때문에 `LOST(jump)`를 냈습니다. 0.05 s 이상 간격으로 고쳤습니다 |
| 확인하지 못한 것 | 실기, 시뮬레이터, 다른 LIO. 실제로 길을 잃는 상황(`LOST`의 참 양성) |

## 알려진 한계

- **지도 기준 판정이 아닙니다.** 누적 오차(drift)가 커져도 위치가 매끄럽게 나오면 `TRACKING`입니다. 지도 정합(relocalization) 모듈이 생기면 그 정합 점수로 `DEGRADED`·`LOST`를 다시 정의해야 합니다.
- **SW 계약(#28)과 QoS·주기 표기가 다릅니다.** 타입과 번호는 [SW 인터페이스 계약](sw-contract.md)과 같습니다(`hn_interfaces/LocalizationStatus`, `status`). 계약 표는 QoS를 "reliable, depth 10", 주기를 "스캔마다"로 적었고, 이 노드는 reliable + transient_local depth 1로 변경 시 + 5 Hz heartbeat(200 ms)를 냅니다. reliable·volatile 구독자는 이 발행자와 연결되고, 200 ms 간격은 계약의 위치추정 끊김 판단 300 ms 안입니다. 어느 쪽에 맞출지는 S-005 담당과 SW팀이 정합니다.
- **메시지 정의는 제안입니다.** `LocalizationStatus`에 `status_text`, `fitness` 같은 칸을 더하는 것은 `feat/localization-status-fields`에서 S-005 담당이 정합니다. 그 전까지 사유와 주기는 `/diagnostics`에만 있습니다.
- 대시보드는 `/localization/status`를 `LocalizationStatus`로만 읽습니다. 예전 형식(`DiagnosticArray`)을 담은 기록 bag이나 fixture가 이 저장소에 없어서 읽기 호환은 두지 않았습니다. 예전 형식으로 기록한 bag을 재생하면 대시보드가 형식 오류를 표시합니다.
- 임계값은 11-15 기록 하나로만 확인했습니다.
