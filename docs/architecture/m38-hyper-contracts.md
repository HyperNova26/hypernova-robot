<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M38 · HYPER v1 전용 아키텍처와 인터페이스 계약

2027-01-01 · 기준 커밋 `9419dd8` · [통합 순찰](./m36-integrated-patrol.md) · [고장 정지](./m37-fault-stop.md) · [인수 조건](./patrol-acceptance.md)

[M44 실행 안내](./m44-handoff.md) · 이 문서의 계약은 M39의 모듈 분리, M42·M43의 복구 및 수신 진단, [M45 안전 제어](./m45-safety-control.md)를 포함한다.
[M46 L3 관측기](./m46-l3-observer.md)는 별도 빌드에서 IF-12의 STATUS·FB만 처리한다. PCBA·R7 모의 구동 권한을 L3에 적용하지 않는다.
아래 시험 횟수와 기준 커밋은 M38 시점의 기록이다.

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

기준 ROS 인터페이스는 정찬원의 `44c6847`에서 추출하고 [빌드 입력 대조](../../ros_pkgs/hn_patrol/test/m32_bundle.py)로 확인한다.
[M48](./m48-restart-handoff.md)에서 `Supervisor`는 기동 시 지정한 `FeedbackSession`과 각 `ControlWindow`, `PosturePermit`, 디코딩한 `DeviceFeedback`의 세션을 대조한다.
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
| 이력 | `GET /api/events?after=순번`과 `GET /api/report/실행ID`로 읽는다. [DB 재기동 검사](../../ros_pkgs/hn_gateway/test/m34_restart.py)가 임무·점검·충전 이력을 대조한다. | 재기동 시 이전 목표·주행 세대·위치 확인과 경로 승인을 재사용하지 않는다. |

[경로 검토](../../ros_pkgs/hn_patrol/hn_patrol/corridor.py)는 같은 정지 상태에서도 재개안과 조기 귀환안을 따로 만든다.
승인 시 지도·경로 판본, 실행·시도·구간, 검토 순번과 금지 구역을 다시 대조한다. 수동 조종권을 새로 받으면 같은 위치에서도 이전 승인은 폐기된다.
[검토 회귀 시험](../../ros_pkgs/hn_patrol/test/test_review_return.py)은 승인 후 출발 전의 배터리·정지·자세 변화도 검사한다.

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
  물리 계산으로 20 ms를 소진해도 [기존 수신 처리](../../ros_pkgs/hn_patrol/test/state_service.py)가 대기 없이 한 주기 총 6회까지 조회를 보충한다. 추가 조회 시작 예산은 1 ms다.
- 몸체 `trunk` 기준 전후·좌우 m/s, 회전 rad/s를 사용한다. 허가는 최장 80 ms다. 별도 시계인 MCU에는 남은 시간만 전달한다.
  최종 허가, 운영자·수동 기한, 상태·관측 만료 중 가장 빠른 기한을 지킨다. 20 ms 제어 주기와 여유를 합쳐 23 ms 미만이면 거부하며 최대 40 ms를 전달한다.
- 자동 주행 중 같은 방향의 속도 갱신이 두 토픽에 엇갈려 도착할 수 있다.
  [수신 어댑터](../../ros_pkgs/hn_patrol/hn_patrol/velocity_lease.py)는 기존 8 ms 조회 예산과 처음 읽은 허가의 잔여 기한 안에서 완전한 쌍을 다시 읽는다.
  서로 다른 수신 시점의 필드를 조합하지 않는다. 0, 철회, 반전, 수동 입력 불일치에서는 이 재조회를 하지 않는다.
- MCU 기동에는 전원 정상과 세 안전 입력 확인이 모두 필요하다. 인터록 해제·비상정지 해제·접촉기 닫힘을 한 번에 읽고 전원과 별개로 만료시킨다.
  어느 쪽이든 이상 또는 **2 ms 이상 갱신 중단**이면 일반 주행·자세 유지·제동 출력을 막는다. 경계 시각에 도착한 새 표본으로 차단을 취소할 수 없다.
- 속도가 0이어도 명목 자세를 자동으로 출력하지 않는다. 가상 보드 기동에 성공한 첫 주기는 `SIM_BOOTSTRAP`, 이후는 해당 주기의 `HOLD`와 직전 12축 피드백이 필요하다.
  보행에는 별도의 최종 이동 허가가 필요하며, 정책 입력인 몸체 회전행렬은 직교성과 행렬식 +1을 만족해야 한다.
- 정지 전환은 [M37 규칙](./m37-fault-stop.md)을 따른다. 이미 인터록이 걸렸으면 추가 CUT이나 제동을 요청하지 않는다.
  M45부터 `host_stop`은 [가상 IF-12 인계 프레임](../../firmware/hn_link/README.md)을 보낸다. 전원 차단, 제동 응답, 관절 정지, 기체 지지와 재출발 승인은 각각 별도로 판정한다.

## 3. 변경할 때 지킬 범위

| 변경 | 수정할 곳 | 그대로 유지할 것 |
| --- | --- | --- |
| 동일 보드의 핀·버스 연결 | [보드 매핑](../../firmware/hn_link/src/mapping.c), 설정 판본과 독립 시험 기대값. 실제 GPIO·DMA 핀 설정은 실기 드라이버에 귀속 | 논리 축 순서 FL·FR·RL·RR, 다리마다 hip·thigh·calf. 임무·정책·관절 한계 |
| 경로·배터리 알고리즘 | 경로 계산기 또는 에너지 모델. 승인 통로, 필수점, 복귀와 예비량 10%p를 재검증 | 웹 요청 식별자, 취소·정지 절차, 보행·버스 형식 |
| 보행 알고리즘 | 정책 구현과 [관측 변환](../../runtime/hn_runtime/observation.py). 정지 확인 후 새 세대에서 초기화 | 몸체 속도·중력·높이, 지형 높이 187칸, 12축 위치·속도 입력과 명령. 팀 v0.1 한계와 최종 허가 검사 |
| 전압 등 선택 계측 추가 | 수집부와 장치 변환기에서 값·단위·유효 여부 지정. 알려지지 않은 상태는 미측정으로 전달 | 필수 피드백 12축과 기존 정책 입력. 선택값으로 이동을 허가할 수 없음 |
| 새 안전 필수 센서 또는 단위·의미 변경 | 메시지 판본과 생산자·소비자를 함께 갱신하고 누락·지연·역순·미지원 판본 시험 | 기존 판본의 필드 의미를 바꾸거나 미지원 입력에 정상 기본값을 부여하지 않음 |

M38 당시 관제에서 지정하던 우회 계산기는 [M39 임무 조립부](../../ros_pkgs/hn_patrol/hn_patrol/sim_mission.py)로 옮겼다.
현재 경계와 SIM에 남은 입출력 코드는 [M39 코드 구조](./m39-layer-separation.md)를 따른다.

## 4. 재현과 판정

저장소 루트에서 [M36의 ROS·지도·MuJoCo 준비](./m36-integrated-patrol.md)와 [펌웨어 시험 준비](./m37-fault-stop.md)를 적용한다.
전용 로컬 ROS 도메인과 Fast DDS만 사용한다. 실제 CAN·UART·모터나 플래시 장치를 열지 않는다.

~~~bash
bash firmware/hn_control/test/verify_runtime.sh --contracts
bash ros_pkgs/hn_patrol/test/verify_sim.sh --m38
~~~

첫 명령에 `--arm`을 추가하면 기존 Cortex-M4 명령어 에뮬레이션도 실행한다. 두 번째 명령은 독립 안전 판정 시험 후 M36의 `patrol`을 실행한다.
출력 경로는 각각 `M38 build and reports`와 `M36 build and reports`로 표시한다.

| 시험 | 이번 실행 결과 |
| --- | --- |
| [배선 대조와 정책 교체](../../firmware/hn_control/test/m38_contracts.py) | PCBA·R7 가상 배선별 397주기, GO 송수신 4,764쌍, 관절 궤적 7,543표본 일치. R7 한 부팅에서 정지 후 SteeringTrot → OmniTrot 전환, 총 619주기 후 다시 정지 |
| [선택 전원 정보](../../firmware/hn_control/test/test_m38_feedback.py) | 유효한 24 V·81%를 추가해도 정책 관측 7개 동일. 미측정과 측정된 0% 구별 |
| [안전 판정](../../ros_pkgs/hn_patrol/test/m38_guard_probe.py) | 미지원 판본, 비상정지, 보류, 모드 불일치, 시각 역행·만료·미래·정체를 검사. 진단 단독 허가 0건 |
| [고장 주입](../../firmware/hn_control/test/m38_faults.py) | 주행 중 인터록·전원 차단·전원 관측 만료는 추가 송신 0건. 자세 유지부터 제동까지 CRC 오류가 지속된 경우 11축 응답과 오른쪽 뒷다리 종아리 1축 실패를 구분 |
| 회귀 | M37 15건과 M38 배선·정책·고장 기록이 일반 빌드와 ASan·UBSan 빌드에서 일치. Cortex-M4 기존 16개 결과 단어도 호스트와 일치 |
| 독립 감시기 | M1 단독 빌드와 24개 시험 통과. 낙상 후 상태 입력을 회복해도 보류 유지 |
| [12축 통합 순찰](../../ros_pkgs/hn_gateway/test/m36_audit.py) 재실행 | 두 임무와 점검 세 곳, 수동 개입 64주기, 우회 재승인·선충전·귀환 완료. 5,125주기, 모터 응답 61,500개, CRC 오류 0건. 최종 정지 `SUPPORTED` |

통합 과정에서 상태 수신과 관련된 두 가지 보류를 관측했다. 첫 귀환 중 순찰 관측기에 남은 이전 허가는 18.5 ms만 남아 이동을 중단했다.
최신 상태 수신을 적용한 뒤 두 번째 귀환에서는 서로 다른 속도의 `Twist`와 `Motion`을 한 번에 읽어 정지했다.
이후 같은 세대에서 새 이동을 시도하자 정책 세션이 `OWNER`로 거부했다. 해당 시도는 순찰 실패로 기록했다.
같은 방향의 자동 갱신에 두 토픽 재조회를 적용하고, 시각·세대·정지 검사를 유지한 채 [회귀 시험](../../ros_pkgs/hn_gateway/test/test_m36_control.py)을 추가했다.

별도로 수동 개입 중 928번째 주기에서 `SHORT_LEASE`가 발생했다. 최초 검사에서 약 26 ms가 남았고 송신 직전에는 23 ms 기준에 미달했다.
새 수동 입력으로 이전 명령의 기한을 연장하지 않았다. 이 실행은 안전 차단을 확인했으나 임무 완주에는 실패했다.
같은 빌드와 기한으로 순찰을 다시 실행해 완주했다. 최종 충전소 오차는 9.04 cm, 잔량은 12.54%였다.
기록과 계측 빌드의 물리 재생이 일치했고 SQLite 재기동 두 번 모두 이전 주행 권한이 되살아나지 않았다.
동일 빌드의 두 실행 중 한 번만 완주했으므로 반복 운행 안정성은 미확인이다.

고장 4건 모두 재출발을 차단했으나 5초 독립 관측에서 모두 `UNSAFE`였다. **F15 기체 지지는 실패로 유지한다.**
정상 순찰은 전정대 인근 단거리 모의 경로를 사용한다. 실제 건물 일주, 장거리 도서관 왕복, 학습 정책 4999의 보행과 실물 안전은 이 시험으로 승인하지 않는다.
