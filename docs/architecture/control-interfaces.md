<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HYPER 제어 인터페이스와 계층별 변경 범위

2027-01-02 · HYPER v1 한 대 · 로컬 MOCK·SIM · [시스템 구성](./single-robot-patrol.md)

**한 기체의 실행 경로와 변경 책임을 고정한다.** 대상은 Jetson Orin Nano, STM32G474RE, GO-M8010-6 12축이다.
Jetson과 MCU 사이는 CAN FD, MCU와 네 다리 사이는 다리별 RS-485 4 Mbps로 설계한다.
여기서 확정한 범위는 SW와 가상 장치의 계약이다. 보드 핀, 전기적 동작, 모터 보정과 실물 보행은 미검증이다.

## 1. 실행 권한과 의존 방향

~~~mermaid
flowchart TD
    UI["관제 · 한 운영 세션"] -->|요청과 승인| Q["순찰 · SQLite 큐"]
    Q -->|승인 경로| N["Nav2"]
    Q -->|제어권 요청 · 철회| G["이동 권한 판정"]
    UI -->|수동 입력 · 데드맨| A["세션과 수동 인계 확인"]
    A -->|조종 요청| G
    N -->|후보 속도| G
    S["센서 · 위치 · 장치 상태"] --> M["상태 감시"]
    M -->|GuardAssessment| G
    M -->|RobotState · GuardAssessment| Q
    G -->|Motion과 Twist| R["수신 · 만료 검사"]
    R -->|허가된 목표 속도| P["보행 정책"]
    P -->|12축 위치 제안| V["세션 · 관절 한계 · 최종 허가 검사"]
    V -->|IF-12| C["MCU 제어 · 정지 · 시간 감시"]
    C --> B["보드 매핑 · UART · 모터"]
    B -->|응답| C
    C -->|STATUS와 다리별 FB| D["장치 피드백 변환"]
    D -->|관절 관측| P
    D -->|상태 · 고장| S
    E["물리 비상정지"] -->|독립 모터 전원 차단| B
    E -->|상태 입력| C
~~~

화살표는 데이터 흐름이다. 수동 입력도 게이트웨이와 순찰 어댑터에서 소유자, 임무 보류, 취소 완료와 정지를 확인한 후에만 요청한다.
현재 통합 SIM은 관제·임무·보행 연결부를 한 호스트에서 실행한다. 감시기, 최종 속도 판정기, Nav2와 가상 MCU 브리지는 별도로 실행한다.
[Jetson 배치 설계](./single-robot-patrol.md)의 프로세스 분리와 실기 드라이버까지 완료했다는 의미는 아니다.

| 경계와 단일 책임 | 고정 입력과 출력 | 실패 시 처리 |
| --- | --- | --- |
| 관제 → [임무 큐](../../ros_pkgs/hn_patrol/hn_patrol/queue.py) | `command(request_id, action, **params)`, 판본을 지정한 승인과 예약. 한 기체에 실행 중인 임무는 최대 1개 | 동일 요청 재처리 방지, 이전 판본 거부. SQLite 확정 후에만 목표 공개 |
| [순찰 엔진](../../ros_pkgs/hn_patrol/hn_patrol/engine.py) ↔ Nav2 | `tick(Observation)`, `snapshot()`, `arrive(goal_id, run_id, attempt, …)`. 지도는 `pair360_map`, 위치 m, 각도 rad, 잔량 0~1 | 이전 시도의 결과 무시. 취소 완료와 측정 정지 전에는 제어권 인계 금지 |
| 감시기 → 순찰·속도 판정기 | 기존 `RobotState`와 [GuardAssessment v1](../../ros_pkgs/hn_sim_interfaces/msg/GuardAssessment.msg). 자격 판정 자체로는 이동 불가 | 판본 오류, 시각 역행, 만료, 보류, 비상정지 시 차단. 진단 문구로 복구하지 않음 |
| 자동·수동 → [이동 권한 판정기](../../ros_pkgs/hn_motion_guard/src/guard_nav.cpp) | [Request](../../ros_pkgs/hn_sim_interfaces/msg/Request.msg), Nav2 후보, 소유자와 세대. 최종 출력은 [Motion](../../ros_pkgs/hn_sim_interfaces/msg/Motion.msg)과 호환용 `/cmd_vel` | 두 출력의 속도·허가가 일치해야 사용. 철회한 세대는 재사용 불가 |
| [보행 세션](../../policies/hn_policy/patrol.py) ↔ 정책 | `reset()`, `act(state)`, 기체 판본·축 이름·게인. 출력은 이름이 선언된 관절 12개의 위치 rad | 관측·명령·잔여 기한 재검사. 한계 초과와 전송 직전 철회는 해당 제안 폐기 |
| 장치 → [가상 MCU](../../firmware/hn_control/include/hn_board.h) | [IF-12 v1](../../firmware/hn_link/README.md) 64바이트. 부팅 ID 쌍, 보드·설정 ID, 세대, 순번, 다리 4개, 기한, CRC | 누락·오염·세션 불일치 시 묶음 거부. 수락과 12축 응답 완료를 별도 기록 |
| MCU → [장치 피드백](../../runtime/hn_runtime/feedback.py) | 직전 주기의 STATUS 1개와 FB 4개를 검증해 검증한 세션을 포함하는 불변 `DeviceFeedback` 생성. 위치 rad, 속도 rad/s, 토크 N·m, 선택 전압 V와 잔량 0~1 | 응답 불일치, 유효한 접촉기 열림, 도킹·충전·비상정지 등은 정책 입력 전에 거부. 미측정 전압·잔량은 `None` |
| MCU → [진단과 이력](../../ros_pkgs/hn_gateway/hn_gateway/diagnostics.py) | 최초 정지 원인, 추가 고장 축, 제동 응답·실패·취소, 별도 SIM 지지 관측 | IF-07 `emergency`로 공통 정지 표시. `motor_fault_codes`에는 해당 모터가 보고한 코드만 유지. 재출발 권한 없음 |

기준 ROS 인터페이스는 정찬원의 `44c6847`에서 추출하고 [빌드 입력 대조](../../ros_pkgs/hn_patrol/sim/sim_bundle.py)로 확인한다.
[M48](./patrol-scenarios.md)에서 `Supervisor`는 기동 시 지정한 `FeedbackSession`과 각 `ControlWindow`, `PosturePermit`, 디코딩한 `DeviceFeedback`의 세션을 대조한다.
호스트·MCU 부팅 ID와 세대, 보드·설정이 일치해야 한다. 이 변경은 호스트 내부에 적용한다.
기존 `hn_interfaces`, IF-12와 GO 프레임 형식은 유지한다. 새 메시지는 로컬 SIM 전용 `hn_sim_interfaces`에 둔다.
통합 구성은 `HN_BUILD_M5=ON`으로 감시기와 소비자를 함께 빌드한다. 독립 M1 관측기만으로는 이 구성에 이동 자격을 제공할 수 없다.

### 관제 요청과 위치 복구

[HTTP 서버](../../ros_pkgs/hn_gateway/hn_gateway/server.py)는 같은 출처의 JSON 요청을 처리한다. 조종권은 한 세션에만 발급한다.
[명령 형식](../../ros_pkgs/hn_gateway/hn_gateway/protocol.py)은 로컬 관제와 원격 SIM 어댑터에서 함께 검사한다.
[게이트웨이](../../ros_pkgs/hn_gateway/hn_gateway/gateway.py)가 세션, 조종권과 중복 요청을 확인한다.
아래 HTTP 경로는 로봇 측 API다. 외부 단말의 접속과 계정 검사는 [중계기](../../runtime/cloud/relay.py)가 담당한다.

| 경계 | 요청·응답 | 거부·만료 조건 |
| --- | --- | --- |
| 세션 | `POST /api/claim`의 `operator`로 토큰을 받고 `X-HN-Session`으로 전달한다. `GET /api/state`에서 최신 `session.ticket`과 `queue_version`을 읽는다. | 조회는 조종권을 연장하지 않는다. `POST /api/heartbeat`의 증가하는 순번과 유효한 화면 응답이 필요하다. 1.5초 만료 또는 반납 시 회수한다. |
| 임무 | `POST /api/command`에 `request_id`, `ticket`, `action`, `params`를 보낸다. 큐 변경 시 `params.expected_queue_version`을 전달한다. | 같은 세션의 재시도는 원래 ID를 유지한다. 응답 재조회로 승인·실행 횟수를 늘리지 않는다. 조종권이 바뀌면 이전 출발·재개 응답을 재사용할 수 없다. 상태와 판본을 다시 확인한다. |
| 위치 | [복구 관제](../../ros_pkgs/hn_gateway/hn_gateway/recovery_gateway.py)의 `CONFIRM`에서 `confirm_position`에 실행 ID, 큐 판본, `token`을 전달한다. | 관측이 만료되거나 세션이 끊기면 후보를 폐기한다. 감시기의 위치 보류 재검사는 로컬 SIM에 한정하며 이동 허가를 만들지 않는다. |
| 경로 | `REVIEW`에서 재검토한 뒤 `resume`에 같은 `run_id`, 갱신한 큐 판본과 해당 경로의 `detour_token`을 보낸다. | 위치 토큰과 경로 토큰은 교환할 수 없다. 검토 실패, 시작점 불일치, 잔량 부족 또는 다른 고장이 있으면 보류한다. |
| 검토 중 조기 귀환 | 남은 점검을 포기할 때는 현재 실행과 큐 판본을 확인하고 `return`에 `return_review.token`을 `return_token`으로 보낸다. | 검토가 필요한 상태에서 귀환안이 없거나 승인값이 다르면 `RETURN_APPROVAL_REQUIRED`다. 재개와 귀환의 승인값은 서로 대체할 수 없다. |
| 이력 | `GET /api/events?after=순번`과 `GET /api/report/실행ID`로 읽는다. [DB 재기동 검사](../../ros_pkgs/hn_gateway/sim/audits/restart_audit.py)가 임무·점검·충전 이력을 대조한다. | 재기동 시 이전 목표·주행 세대·위치 확인과 경로 승인을 재사용하지 않는다. |

[경로 검토](../../ros_pkgs/hn_patrol/hn_patrol/corridor.py)는 같은 정지 상태에서도 재개안과 조기 귀환안을 따로 만든다.
승인 시 지도·경로 판본, 실행·시도·구간, 검토 순번과 금지 구역을 다시 대조한다. 수동 조종권을 새로 받으면 같은 위치에서도 이전 승인은 폐기된다.
[검토 회귀 시험](../../ros_pkgs/hn_patrol/test/test_mission_returns.py)은 승인 후 출발 전의 배터리·정지·자세 변화도 검사한다.

### 통합 SIM의 ROS 2 연결

| 토픽 | 발행자와 소비자 | 책임 |
| --- | --- | --- |
| `/sim/guard/robot_state`, `/sim/guard/assessment` | `guard_monitor` → `hn_patrol`. `hn_motion_guard`도 판정 메시지를 받음 | 기체 상태와 이동 자격을 구별하고 원래 시각을 보존 |
| `/sim/m5/request` | `hn_patrol` → `hn_motion_guard` | 제어권 취득·앱 응답·자동 허가·수동 입력·정지. 직접 보낸 Nav2 속도는 거부 |
| `/cmd_vel_nav` | `controller_server` → `hn_motion_guard` | 자동 후보만 전달. `/cmd_vel_recovery`의 복구 출력은 격리 |
| `/sim/m5/decision`, `/cmd_vel` | `hn_motion_guard` → `hn_sim_nav` | 유일한 주행 결정과 속도 쌍. `hn_patrol`은 결정만 별도로 관측 |
| `/sim/guard/diagnostics` | `guard_monitor` → 관제·시험 도구 | 표시 문구와 상세 원인을 바꿔도 주행 자격과 유효시간은 유지 |

### 수신 전용 SIM

[단일 다리 관측기](../../ros_pkgs/hn_device/BENCH.md)는 통합 주행과 분리된 구성이다.
가상 MCU가 `/sim/m4/rx`로 [BenchFrame](../../ros_pkgs/hn_sim_interfaces/msg/BenchFrame.msg)을 전달한다.
관측기는 `/sim/m4/diagnostics`의 `DiagnosticArray`와 CSV에 같은 필드를 기록한다.
`bench_version=1`에서 `observation`은 현재 관측 품질, `hazards`는 누적 위험, `first_hazard_ms`는 호스트의 최초 감지 시각이다.
세 축이 정지해도 기체 지지는 `UNKNOWN`이다. 이동과 재기동 허가는 항상 거짓이며 MCU 송신 경로가 없다.

## 2. 시간과 정지 계약

- 예약 시각과 이력은 업무 시각이다. 임무 UUID, ROS 실행 번호·제어 세대·결정 순번, MCU 부팅 세션·전송 순번은 구분한다.
- `/sim/guard/assessment`는 로컬 Fast DDS의 reliable·volatile·depth 1이다. SIM 시각(ns)이 전진해야 허가를 갱신한다.
  같은 호스트의 단조 시계(ms)로 평가 후 120 ms 미만만 유효하다. v1은 자동·수동 공통 안전 조건을 사용한다. 둘 중 하나라도 거짓이면 양쪽을 차단한다.
  속도 판정기는 단일 발행자 이름과 GID도 대조한다. 정지 관측은 보류 중에도 가능하다. `reason`과 `/sim/guard/diagnostics`는 표시·분석용이다.
- [순찰 관측기](../../ros_pkgs/hn_patrol/hn_patrol/ros_nav.py)는 12축 SIM에서 최신 결정 한 개를 읽는다.
  [독립 속도 수신기](../../ros_pkgs/hn_patrol/hn_patrol/guarded_sim_nav.py)는 승인과 철회를 순서대로 처리한다.
  물리 계산으로 20 ms를 소진해도 [기존 수신 처리](../../ros_pkgs/hn_patrol/sim/state_service.py)가 대기 없이 한 주기 총 6회까지 조회를 보충한다. 추가 조회 시작 예산은 1 ms다.
- 몸체 `trunk` 기준 전후·좌우 m/s, 회전 rad/s를 사용한다. 허가는 최장 80 ms다. 별도 시계인 MCU에는 남은 시간만 전달한다.
  최종 허가, 운영자·수동 기한, 상태·관측 만료 중 가장 빠른 기한을 지킨다. 20 ms 제어 주기와 여유를 합쳐 23 ms 미만이면 거부하며 최대 40 ms를 전달한다.
- 자동 주행 중 같은 방향의 속도 갱신이 두 토픽에 엇갈려 도착할 수 있다.
  [수신 어댑터](../../ros_pkgs/hn_patrol/hn_patrol/velocity_lease.py)는 기존 8 ms 조회 예산과 처음 읽은 허가의 잔여 기한 안에서 완전한 쌍을 다시 읽는다.
  서로 다른 수신 시점의 필드를 조합하지 않는다. 0, 철회, 반전, 수동 입력 불일치에서는 이 재조회를 하지 않는다.
- MCU 기동에는 전원 정상과 세 안전 입력 확인이 모두 필요하다. 인터록 해제·비상정지 해제·접촉기 닫힘을 한 번에 읽고 전원과 별개로 만료시킨다.
  어느 쪽이든 이상 또는 **2 ms 이상 갱신 중단**이면 일반 주행·자세 유지·제동 출력을 막는다. 경계 시각에 도착한 새 표본으로 차단을 취소할 수 없다.
- 속도가 0이어도 명목 자세를 자동으로 출력하지 않는다. 가상 보드 기동에 성공한 첫 주기는 `SIM_BOOTSTRAP`, 이후는 해당 주기의 `HOLD`와 직전 12축 피드백이 필요하다.
  보행에는 별도의 최종 이동 허가가 필요하며, 정책 입력인 몸체 회전행렬은 직교성과 행렬식 +1을 만족해야 한다.
- 정지 전환은 [M37 규칙](./firmware-system-acceptance.md#제어권과-고장-처리)을 따른다. 이미 인터록이 걸렸으면 추가 CUT이나 제동을 요청하지 않는다.
  M45부터 `host_stop`은 [가상 IF-12 인계 프레임](../../firmware/hn_link/README.md)을 보낸다. 전원 차단, 제동 응답, 관절 정지, 기체 지지와 재출발 승인은 각각 별도로 판정한다.

## 변경할 때 먼저 볼 코드

| 변경 | 수정 위치 | 변경 후 확인할 경계 |
| --- | --- | --- |
| L3 배선·수신 진단 | [L3 핀 생성기](../../firmware/hn_control/boards/l3/pins/generate.py)와 [수신부](../../firmware/hn_control/boards/l3/rx/) | [단일 다리와 12축 검사](./l3-receiver.md)를 분리한다. 3축 진단 성공으로 이동 허가를 발급하지 않는다. |
| PCBA·R7 GPIO 핀 변경 | [설계별 핀 표와 생성기](../../firmware/hn_control/boards/pcba_r7/pins/) | 설계 판본·예약선·충돌·미확인 입력을 대조하고 [수신 묶음](./l3-receiver.md#pcbar7-수신-회귀)을 두 보드 모두 재검사 |
| 위치 상실과 승인 | [독립 관측](../../ros_pkgs/hn_patrol/hn_patrol/absolute_fix.py), [복구 상태](../../ros_pkgs/hn_patrol/hn_patrol/recovery.py), [관제](../../ros_pkgs/hn_gateway/hn_gateway/recovery_gateway.py) | 위치 확인·경로 승인 분리, 보류 중 영속도, 세션 해제와 재기동 시 승인 폐기 |
| 같은 보드에서 다리별 UART 연결 변경 | [보드 매핑](../../firmware/hn_link/src/mapping.c)과 구성 ID | 호스트와 MCU가 같은 매핑으로 정방향·역방향 조회. [독립 기대값](../../ros_pkgs/hn_device_protocol/test/test_mapping.cpp)으로 포트와 24개 시험 슬롯 확인 |
| 장치 상태 해석, 선택 계측 추가 | [피드백 변환](../../runtime/hn_runtime/feedback.py)과 해당 수집부 | 세션·순번·CRC·측정 시각이 맞는 STATUS 1개와 FB 4개만 채택. 미측정은 `None`, 0과 구별 |
| 몸체·지형 센서 입력 변경 | [SensorPort와 관측 변환](../../runtime/hn_runtime/observation.py) | 단위·시각·형상과 갱신 주기를 검사한 뒤 축 순서를 변환. 관측 실패 시 이전 결과 폐기 |
| 보행 정책 변경 | [정책 세션](../../policies/hn_policy/session.py)과 실행기에서 전달하는 정책 생성 함수 | 정지 확인, 세대 교체, `reset`과 `act`, 12축 위치·게인·[공통 한계](../../policies/hn_policy/limits.py) 확인 |
| 자동·수동 전환 또는 만료 조건 변경 | [소유자 검사](../../runtime/hn_runtime/motion.py), [잔여 시간](../../ros_pkgs/hn_patrol/hn_patrol/control.py), [호스트 제어](../../runtime/hn_runtime/supervisor.py) | 수동 키를 놓은 세대의 재사용 금지. 추론 전후 모두 원래 기한 유지 |
| 통로 폭·우회와 재진입 | [경로 계산](../../ros_pkgs/hn_patrol/hn_patrol/corridor_geometry.py), [스캔 처리](../../ros_pkgs/hn_patrol/hn_patrol/patrol_scan.py)와 [임무 조립](../../ros_pkgs/hn_patrol/hn_patrol/sim_mission.py) | 계산은 임무 상태를 변경하지 않는다. 경유지·통로·장애물과 재진입 방향을 검사한다. |
| 재개·조기 귀환 승인 | [순찰 실행기](../../ros_pkgs/hn_patrol/hn_patrol/corridor.py) | 제안과 승인 시 같은 실행·판본·구간을 대조한다. 남은 순찰과 귀환의 소요량, 승인값과 종료 결과는 따로 검사한다. |
| 화면·명령 형식 | [공통 필드 검사](../../ros_pkgs/hn_gateway/hn_gateway/protocol.py)와 [게이트웨이](../../ros_pkgs/hn_gateway/hn_gateway/gateway.py) | 로컬과 원격에서 같은 요청을 수락한다. 세션과 요청 ID, 큐 판본, 수동 조종권은 로봇 측에서 재검사한다. |
| 관제 연결·배포 주소 | [중계 및 기체 공통 처리](../../runtime/cloud/common.py)와 [배포 설정](../../runtime/cloud/profiles/) | 정지와 키 해제를 먼저 처리한다. 재접속으로 이전 조종권이 살아나지 않는지 확인한다. |
| 관절 이력과 보고서 | [저장·조회 형식](../../ros_pkgs/hn_patrol/hn_patrol/blackbox.py)과 [원시 재생](../../tools/hn_sim/replay/replay.py) | 실행별 주기와 누락 수를 확인하고 12축 목표·관측을 버스 기록과 대조한다. |

실제 GPIO 핀과 DMA 설정은 실기 드라이버에서 확인할 영역이다. 포트 매핑에 넣은 영점·방향·감속비는 합성 시험값이다.
안전에 필수인 센서나 기존 필드의 단위·의미를 바꿀 때는 양쪽 계약과 누락·지연·미지원 판본 시험을 함께 갱신한다.

## 한 주기의 제어권

1. 최종 속도 판정기가 허가한 명령을 수신한다. `MotionOwner`는 자동·수동 전환, 방향 변경과 정지 조건을 확인한다.
   `motion_budget`은 운영자, 속도, 수동 입력 중 가장 먼저 끝나는 기한과 원본 상태 시각을 대조한다.
2. [SIM 연결부](../../firmware/hn_control/sim/policy_drive.py)가 호스트 입력을 `ControlWindow`로 옮긴다.
   [가상 장치](../../firmware/hn_control/sim/if12_feedback.py)는 R7 시험 세션과 브리지 응답을 확인한다.
   [가상 센서](../../firmware/hn_control/sim/policy_observation.py)가 MuJoCo 상태와 LiDAR 입력을 제공한다.
3. `Supervisor`는 직전 주기 피드백을 받아 정지 자세 또는 보행 제안을 계산한다.
   첫 자세와 정지 복귀는 호스트가 담당한다. 정지 표본 401개와 새 세대를 확인한 뒤 정책을 설치하고, 설치 후 새 관측과 새 허가를 요구한다.
4. [수신부](../../ros_pkgs/hn_patrol/hn_patrol/guarded_sim_nav.py)가 철회와 전송을 같은 잠금으로 직렬화한다.
   송신 직전 제안과 원본 상태·기한을 재검사해 23~40 ms만 전달한다. 전송 함수는 한 번만 유효하며 수신부 호출이 끝난 뒤에는 사용할 수 없다.
5. 전송 시작 전 최종 거부 네 종류만 `FinalVeto`로 구분한다. 전원 감시가 켜진 SIM에서 이때만 MCU의 자세 유지 가능성을 검사한다.
   전송이 시작된 뒤의 오류에는 이 경로를 사용하지 않는다. 기체 지지와 재출발은 [M37 판정](./firmware-system-acceptance.md#제어권과-고장-처리)을 유지한다.

호스트 제어는 시험 파일, ROS 노드, MuJoCo, 관제 모듈을 가져오지 않는다.
정책 모듈도 오프라인 한계 검사 도구를 가져오지 않는다. [계층 시험](../../runtime/test/test_control_layers.py)이 이 의존 방향을 검사한다.
프로세스 시작, 지도·가상 센서 준비, MCU 브리지와 물리 재생은 SIM 실행기에 남는다. Jetson 실기 서비스와 핀 드라이버는 이번 검증 범위 밖이다.

## 정책을 교체할 때 지킬 계약

1. **정책 등록** · 모델 출처와 사용 조건, 가중치·어댑터·입출력 명세의 해시, 기체와 URDF 판본을 묶는다.
   좌표계, 센서 출처, 관측 순서와 정규화, 추론 주기, 관절 이름, 기준 자세, 출력 단위·배율을 실행 전에 대조한다.
2. **기체 호환성** · `44c6847`의 `policies/urdf_v0/policy_io.yaml`과 `policies/urdf_v1/policy_io.yaml`은 모두 입력 235개, 출력 12개, 50 Hz다.
   3849는 Go2 기반 대체 기체와 시뮬레이터 지면 높이, 4999는 HYPER v1과 LiDAR 누적 높이 지도를 쓴다. M21에서는 두 가중치를 서로의 설정에 잘못 넣었을 때 로딩이 거부되는 것을 확인했다.
3. **추론** · 어댑터는 승인된 몸체 속도와 유효한 센서 관측을 받아 관절 목표를 제안한다. 기동과 정책 교체 시 이전 행동과 관측 이력을 초기화한다.
   교체는 이동 허가를 회수하고 정지를 확인한 뒤 수행한다. 새 정책은 새 관측과 새 허가를 받아야 한다.
4. **권한 분리** · [인터페이스 기준판](./single-robot-patrol.md) `44c6847`의 `JointTargets`(IF-20 제안)와 `JointCommand`(IF-21)의 의미를 유지한다.
   [공통 제어 경로](./control-interfaces.md#자동-주행과-수동-조종의-공통-입력)가 실행 ID, 세대, 순번, 원래 발급·만료 시각을 대조하고 허가를 한 번만 소비한다.
   어댑터에는 이동 허가 발급, 안전 설정 변경, 장치 직접 송신 권한이 없다.
5. **목표 검사** · [SW팀 관절 한계](./hyper-joint-limits.md)를 모델과 별도로 관리한다. 관절 이름으로 12축을 매핑하고 누락·중복·비유한 값은 거부한다.
   원시 목표와 전송 단위로 변환한 목표 모두에서 축별 한계와 앞다리 결합 제약을 검사한다. 한 축이라도 실패하면 묶음을 폐기한다.
6. **결과 분리** · 기존 4999의 한계 위반 재현과 보정 비교는 회귀 자료로 유지한다. 새 정책의 적합 시험은 원시 목표로 진행한다.
   보정 전후 목표, 실제 적용값, 피드백을 따로 보존한다. 보정 시험의 완주로 원본 정책을 승인하지 않는다.

AI팀의 재학습을 기다리는 동안에는 관측에 따라 정해진 목표를 내는 시험용 정책과 오류를 주입하는 정책으로 계약을 검증한다.
새로 학습한 모델과 외부 사전학습 모델에는 같은 기체 호환성, 평지·회전·정지, 캠퍼스 경로, 지연·유실 회귀시험을 적용한다.

## 자동 주행과 수동 조종의 공통 입력

[`hn_patrol.control`](../../ros_pkgs/hn_patrol/hn_patrol/control.py)은 ROS 초기화, 토픽 발행, 소켓, CAN 입출력 없이 호출할 수 있다.
기체 좌표계에서 앞쪽이 +x, 왼쪽이 +y, 위에서 본 반시계 방향이 +yaw다.
반환 순서는 `(vx, vy, wz)`이고 단위는 각각 m/s, m/s, rad/s다.

~~~python
from hn_patrol.control import forward, keyboard, move, stop

assert forward(.45) == move(vx=.45) == (.45, 0., 0.)
pressed, candidate = keyboard({"W"}, deadman=True)
assert pressed and candidate == forward(.45)
assert keyboard({"W", "S"}, deadman=True) == (False, stop())
assert keyboard({"W"}, deadman=False) == (False, stop())
~~~

| 함수 | 동작 |
| --- | --- |
| `move(vx=0., vy=0., wz=0.)` | 기체 속도 후보를 만든다. 평면 속력 1 m/s, 회전 속력 1.5 rad/s를 넘거나 숫자가 유효하지 않으면 거부한다. |
| `forward(speed=.45)` | 0~1 m/s의 전진 후보를 만든다. 후진은 `move(vx=-.2)`처럼 부호를 명시한다. |
| `stop()` | 영속도 벡터를 만든다. 진행 중인 권한 철회에는 별도 STOP이나 데드맨 해제가 필요하다. |
| `keyboard(keys, deadman=..., speed=...)` | 현재 눌린 키를 `(pressed, candidate)`로 변환한다. 속도는 각 키의 기본값 이하로만 낮출 수 있다. 빈 입력, 여러 키, 알 수 없는 키, 잘못된 속도, 데드맨 해제는 `(False, stop())`을 반환한다. |
| `policy_input(lease, twist, received_ms, now_ms, closed=...)` | SIM 수신기에서 원래 이동 허가와 수신 속도를 대조한다. 수신기가 닫혔거나 검사에 실패하면 영속도를 반환한다. |

앞의 네 함수는 속도 후보를 만들며 권한을 획득하지 않는다.
실제 SIM 소비 시에는 [`GuardedSimNav.command_with_generation()`](../../ros_pkgs/hn_patrol/hn_patrol/guarded_sim_nav.py)이
수신 잠금 안에서 `policy_input()`을 호출한다. 기존 `Twist`와 이동 판정을 원래 정밀도로 대조한 뒤에만 정책 입력을 float32로 변환한다.
이후 지도·장애물·배터리·임무 상태 등 기존 거부 조건이 계속 적용된다.

### SIM 제어권과 정지

1. [`PatrolNav`](../../ros_pkgs/hn_patrol/hn_patrol/ros_nav.py)는 이전 목표의 종료와 실측 정지를 확인한 뒤 새 세대를 요청한다.
   수동 조종은 자동 임무를 보류한 상태에서만 획득한다.
2. AUTO는 Nav2의 `controller_server`가 발행한 `/cmd_vel_nav`만 사용한다.
   [`guard_nav`](../../ros_pkgs/hn_motion_guard/src/guard_nav.cpp)는 발행자와 시각을 확인하며 일반 요청으로 직접 보낸 NAV를 거부한다.
3. TELEOP은 `PatrolNav.teleop_keys(keys, deadman=..., generation=..., issued_ms=...)`를 호출한다.
   인수에는 입력을 관측한 세대와 같은 호스트의 단조 시각(ms)을 담는다. 이전 세대의 입력은 발행하지 않는다.
   반환값 `True`는 요청을 보냈다는 뜻이며 이동 허가는 이후에 결정된다.
   이 함수는 APP을 갱신하지 않는다. 획득 후 해제를 관측하고 다시 눌러야 이동할 수 있다.
4. [M3 Authority](../../ros_pkgs/hn_device/src/authority.cpp)는 M1 판단 120 ms, APP 1,500 ms, 이동 후보 200 ms,
   AUTO의 PERMIT 300 ms를 각각 검사한다. 각 기한에 도달하면 이미 만료된 상태다.
   발행 시점부터 최대 80 ms와 남아 있는 원래 기한 중 가장 이른 시각을 적용한다.
   SIM의 최종 회전 속력 한도는 1 rad/s다.
5. [`VelocityLease`](../../ros_pkgs/hn_patrol/hn_patrol/velocity_lease.py)는 `/cmd_vel`과 `/sim/m5/decision`을 대조한다.
   같은 속도를 다시 받더라도 이전 허가가 연장되지 않는다. 이동 중 데드맨을 놓거나 권한이 만료되면 정지 확인과 새 세대가 필요하다.

이 경로는 SIM의 보행 정책에 넘기는 기체 속도까지 다룬다. 관절 목표 보정, 토크 제한, 하위 장치의 허가 검사는 계속 별도 단계에서 수행한다.
이 모듈에는 실물 구동이나 장치 송신 기능이 없다.

### 가상 MCU의 관절 명령 API

M3의 [장치 프로세스](../../ros_pkgs/hn_device/src/hn_device.cpp)는 AUTO와 TELEOP 양쪽에서
[`prepare_joint_batch()`](../../ros_pkgs/hn_device/src/joint_control.cpp)를 직접 호출한다.
[함수 인수](../../ros_pkgs/hn_device/include/hn_device/joint_control.hpp)는 보드 프로필, 독립 수신한 허가 이력, 현재 시각·세대·피드백, 관절 응답, 결과 프레임 묶음이다.

- 장치가 발행자와 ACK를 확인한 뒤 함수가 원 허가를 한 번만 소비한다. 발급·표본·만료 시각과 [12축 목표](./hyper-joint-limits.md#9-펌웨어와-if-12의-단위-변환)를 검사한다.
- 피드백과 비콘이 유효해야 IF-12 프레임을 만든다. 거부 시 출력 묶음과 대기 허가를 비우고 호출자가 해당 세대를 철회해 STOP을 전송한다.
- 함수 내부에 별도 프로세스나 ROS 발행은 없다. 외부에서 임의로 관절을 구동할 수 있는 엔드포인트를 열지 않는다.
  M3 가상 MCU와 M5 속도 제어, 캠퍼스 MuJoCo는 각각 검증한다. 전체 경로의 통신 단계 감소나 속도 개선은 아직 측정하지 않았다.

### 두 토픽의 수신 순서

가상 장치가 수신한 마지막 속도 허가가 43번인데 그다음 관절 응답 44번의 콜백이 먼저 실행되는 경우를 관찰했다.
서로 다른 토픽이므로 동일한 발행 노드의 메시지여도 이 순서가 생길 수 있다. 원래 구현은 이 경우 즉시 세대를 철회했다.

1. 아직 관측하지 못한 순번에 대해 발행자·실행·세대·시각·피드백·관절 범위를 확인하고 유효한 응답 한 건만 보관한다.
   이 단계에서는 허가를 발급하거나 구동 프레임을 만들지 않는다. 기존 감시 시각도 갱신하지 않는다.
2. 독립 수신한 속도 허가와 전체 값이 일치하면 두 발행자를 확인하고 현재 시각으로 원래 승인 절차를 실행한다.
   대기 한도는 장치의 감시 주기 한 번인 5 ms다. 도착 시각부터 5 ms에 도달하거나 원래 만료 시각에 도달하면 사용할 수 없다.
3. 불일치, 두 번째 응답, 만료, 피드백 유실과 STOP에서 대기값을 폐기하고 철회한다. 세대 재설정 시에도 비운다.
   수신 직전의 피드백 공백은 새 상태가 도착해도 취소되지 않는다. 변경은 SIM에서만 적용한다.

## 제어 계약 재검사

저장소 루트에서 [M36의 ROS·지도·MuJoCo 준비](./patrol-scenarios.md#시나리오별-판정)와 [펌웨어 시험 준비](./firmware-system-acceptance.md#제어권과-고장-처리)를 적용한다.
전용 로컬 ROS 도메인과 Fast DDS만 사용한다. 실제 CAN·UART·모터나 플래시 장치를 열지 않는다.

~~~bash
bash firmware/hn_control/test/verify_runtime.sh --contracts
bash ros_pkgs/hn_patrol/test/verify_sim.sh --m38
~~~

첫 명령에 `--arm`을 추가하면 기존 Cortex-M4 명령어 에뮬레이션도 실행한다. 두 번째 명령은 독립 안전 판정 시험 후 M36의 `patrol`을 실행한다.
출력 경로는 각각 `M38 build and reports`와 `M36 build and reports`로 표시한다.
