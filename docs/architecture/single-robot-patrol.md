<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HYPER v1 한 대의 캠퍼스 순찰 시스템

2027-01-02 · `SW/single-robot-patrol` · ROS 2 Jazzy · Fast DDS · [기준 인터페이스 44c6847](https://github.com/HyperNova26/hypernova-robot/tree/44c6847207db06d232d8eee19bccab473123f815)

**기체 한 대, 임무 큐 하나, 이동 제어권 하나.** 노트북에서 승인한 경로를 순서대로 실행한다.
다음 임무와 충전소까지의 예상 소모량에 10%p를 더해 출발 여부를 판단한다. 중단한 임무가 있으면 다음 예약도 기다린다.

**검증 범위** · 로컬 12축 SIM에서 전정대 단거리 순찰과 예약 점검, 선충전과 귀환을 확인했다.
별도 장거리 시험은 도서관 W2 점검 후 귀환 선회 중 보류됐다. 실제 캠퍼스 완주, 외부 서버 배포와 실물 구동은 미검증이다.
[구간별 결과와 판정](./m48-restart-handoff.md)에서 두 시험을 구분한다.

| 찾아볼 내용 | 기준 문서 |
| --- | --- |
| 처음 실행하거나 실패 지점을 찾을 때 | [준비와 실행 명령](./m44-handoff.md) · [동일 빌드 검사와 기록 재생](./m47-sim-evidence.md) |
| 코드를 변경할 때 | [모듈별 수정 위치](./m39-layer-separation.md) · [인터페이스 계약](./m38-hyper-contracts.md) |
| 임무를 운영할 때 | [예약·충전·보류와 재개](./patrol-execution.md) · [위치 복구](./m42-position-recovery.md) |
| 모터와 안전 조건을 확인할 때 | [L3 관측·가상 제어](./m46-l3-observer.md) · [안전 제어](./m45-safety-control.md) · [물리 차단 설계](./device-integration.md) |
| 기능별 인수 기준을 확인할 때 | [F01~F20](./patrol-acceptance.md) · [이동 권한 결정](../decisions/0008-single-robot-motion-authority.md) · [장치 경계 결정](../decisions/0009-device-boundary.md) |

## 현재 로컬 SIM의 실행 흐름

1. **관제** · 노트북 웹과 로봇 측 클라이언트가 각각 [중계기](../../runtime/cloud/relay.py)에 연결한다.
   [로봇 측 연결](../../runtime/cloud/robot.py)이 요청을 [SIM 어댑터](../../runtime/cloud/sim_client.py)로 전달한다. 관제 서버에서 모터로 직접 명령을 보내는 경로는 없다.
2. **임무** · [게이트웨이](../../ros_pkgs/hn_gateway/hn_gateway/gateway.py)가 세션과 요청을 검증한다.
   [순찰 실행기](../../ros_pkgs/hn_patrol/hn_patrol/engine.py)가 승인 판본과 순서를 저장하고, 배터리·안전 조건에 따라 다음 구간을 결정한다.
3. **이동** · Nav2의 자동 속도와 키보드 입력 중 제어권을 가진 쪽만 [이동 판정](../../ros_pkgs/hn_motion_guard/src/guard_nav.cpp)을 통과한다.
   [호스트 제어기](../../runtime/hn_runtime/supervisor.py)는 [보행 정책](../../policies/hn_policy/session.py)의 12축 목표와 원래 허가 기한을 재검사한다.
4. **응답** · [가상 모터 버스](../../firmware/hn_control/test/loop_bridge.cpp)를 거친 명령으로 MuJoCo 기체가 움직인다.
   다음 주기는 [장치 피드백](../../runtime/hn_runtime/feedback.py)과 센서 관측을 사용한다. 목표 전송, 모터 응답, 몸체 정지와 기체 지지를 각각 확인한다.
5. **기록** · [실행별 관절 기록](../../ros_pkgs/hn_patrol/hn_patrol/blackbox.py)과 방문 결과를 보고서에서 대조한다.
   사건 영상은 전후 각 5초를 저장한다. 재기동하면 이력은 남고 기존 이동 허가는 폐기된다.

아래의 현행 ROS 인터페이스는 기준 커밋의 정의다. 2절의 Jetson 배치와 실기 신호는 목표 설계이며 위 SIM과 구분한다.

## 1. 먼저 고정할 경계

[정찬원 작성 PR #32](https://github.com/HyperNova26/hypernova-robot/pull/32)의 상태 두 종류와 시험 서비스,
[PR #33](https://github.com/HyperNova26/hypernova-robot/pull/33)의 시뮬레이터 입출력을 호환 기준으로 삼는다.
[패키지의 나머지 정의](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_interfaces/CMakeLists.txt#L11-L54)는 필요한 필드와 실제 송수신자가 일치할 때 채택한다.
기존 IF 번호는 협업용 참조로 유지한다.

| 현행 입력·출력 | 신규 시스템에서 지킬 의미 |
| --- | --- |
| 보행 입력 `/cmd_vel`, `geometry_msgs/Twist` | `trunk` 기준 전후·좌우 m/s, 회전 rad/s. 기준 데모는 수신 후 기본 0.5초를 사용한다. 통합 SIM에서는 일치하는 `Motion`의 원래 기한을 적용하며 최대 80 ms다. |
| `/locomotion/status`, `LocomotionStatus` | 변경 즉시와 기본 10 Hz, reliable·transient local·depth 1. 기본 `header.stamp`는 시스템 시각, `sim_time_s`는 별도다. `code`와 `severity`를 구분한다. |
| `/localization/status`, `LocalizationStatus` | 현재 `header`와 `status`만 사용한다. `TRACKING`과 최신 위치·TF가 함께 있어야 Auto를 허용한다. SIM은 정답 위치로 항상 TRACKING을 발행하므로 유실 시험 입력을 별도로 만든다. |
| `/odom`, `/localization/odometry`, `/tf`, `/tf_static` | `odom → trunk`의 몸체 속도로 정지를 확인한다. 지도상 몸체 위치는 같은 시각의 `pair360_map → odom → trunk`로 구한다. 위치추정 출력의 기준점은 `mlx_lidar`이므로 몸체 좌표로 바로 복사하지 않는다. |
| `/lidar/points`, `/lidar/obstacle_points` | 전자는 표시용 원본 점군, 후자는 Nav2 장애물 입력이다. SIM 지면 분리 결과는 실물 센서 성능의 근거로 쓰지 않는다. |
| `/map`, `/keepout_filter_mask` | Nav2의 지도 서버와 마스크 서버가 각각 발행한다. SW는 지도 버전과 실제 반영 여부를 확인한다. |
| `/sim/inject_fault`, `InjectFault` | SIM 시험 도구에서만 호출한다. 관제 명령 목록과 실기 프로세스에서 제외한다. `clear`와 `reset`에는 임무 재개 권한이 없다. |

근거는 [보행 상태 발행 코드](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_robot_state/hn_robot_state/ros_node.py#L2-L16),
[SimNav](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/policies/route_walk/sim_nav.py#L88-L186),
[위치추정 메시지](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_interfaces/msg/LocalizationStatus.msg)다.

## 2. 실행 구조 제안

아래는 Jetson 배치 목표다. M8·M9는 단일 호스트의 로컬 HTTP와 JavaScript 화면을 사용한다.
게이트웨이와 순찰 실행기는 한 이벤트 루프에서 상태와 SQLite를 갱신하고, Nav2와 최종 이동 허가 판정기는 별도 프로세스로 실행한다.

Jetson Orin Nano에서 시스템 SW를 **네 프로세스**로 나눈다. Nav2와 보행 정책은 기존 실행 구성을 활용한다.
웹 요청, SQLite 쓰기, 영상 처리, 점검 응답이 지연돼도 이동 차단과 MCU의 로컬 감시는 계속 동작해야 한다.
그림은 통합 후의 논리 경로다. 로컬 중계 시험에서는 실기 관절 경로를 활성화할 수 없다.

관제 단말은 노트북 웹으로 고정한다. 기체는 현장 핫스팟을 통해 관제 서버에 먼저 연결하며, 노트북은 별도 망에서도 같은 서버에 접속한다.
[배포 설정](../../runtime/cloud/README.md#배포-설정으로-서버-전환)에서 세라프와 클라우드의 공개 주소, 수신 주소, 인증서와 저장 위치를 선택한다.
관제 프로토콜은 동일하다. Fast DDS와 SIM Gateway는 기체 내부에서만 사용한다. 합성 지도 MOCK과 캠퍼스 v3의 12축 SIM을 지원하며 한 번에 한 대만 연결한다.
개인 계정으로 로그인한 관찰자는 상태와 사건 영상을 조회하고, 운영자는 조종권을 받아 임무를 관리한다.
감독자는 화면에서 확인한 조종권을 회수할 수 있다. 계정 생성·비활성화와 역할 변경은 서버 관리 CLI에서 처리한다.
기체는 사건 발생 전후 각 5초의 모의 영상을 별도 HTTPS 연결로 전송한다. 서버가 저장을 확인하기 전까지 기체가 완성본을 보관한다.

~~~mermaid
flowchart TD
    UI["노트북 웹 관제"] <-->|"HTTPS · WSS"| Cloud["관제 서버 · 인증과 중계"]
    GW["hn_gateway · 세션과 요청 검증"] <-->|"기체가 연결하는 WSS"| Cloud
    GW <-->|"예약 · 승인 · 진행 · 이력"| P["hn_patrol · 임무와 큐"]
    P -->|"사건 순번과 시각"| Clip["기체 · 사건 영상과 전송 대기열"]
    Clip -->|"HTTPS · 저장 확인 후 대기본 삭제"| Cloud
    P <-->|"후보 경로 · 승인 구간 추종"| N["Nav2 · 계획과 추종"]
    GW -->|"정지 · 수동 입력 · 연결 상태"| G["hn_motion_guard · 제어권과 이동 허가"]
    P <-->|"실행 허가 요청 · 차단 사유 · 정지 확인"| G
    N -->|"속도 후보 /cmd_vel_nav"| G
    G -->|"/cmd_vel과 Motion"| L["허가 대조 · 보행 정책"]
    L -->|"REAL 관절 목표 후보"| G
    L -->|"SIM 내부 적용"| X["시뮬레이터"]
    S["위치 · 몸체 속도 · 보행 상태"] --> G
    G <-->|"검증한 관절 명령 · 장치 상태"| D["hn_device · 장치 검증과 변환"]
    D <-->|"REAL · CAN FD"| M["STM32G474RE · 축별 감시"]
    M <-->|"RS-485"| J["GO-M8010-6 · 다리별 3축"]
~~~

| 구성 | 담당과 구현 단위 | 멈추거나 재시작할 때 |
| --- | --- | --- |
| 관제 웹 | 버전이 있는 원격 API를 통해 궤적, 경로 편집, 임무 큐, 키보드 조종, 사건과 PDF를 제공한다. | 화면을 다시 열면 로봇에서 스냅샷을 받는다. 브라우저의 이전 조종 입력을 복원하지 않는다. |
| 관제 서버 | 장치 키와 개인 계정을 따로 인증한다. 권한을 검사하고 제어 요청과 응답을 중계한다. 감사 기록과 사건 영상을 보관한다. | 중계기가 세션을 대신 갱신하지 않는다. 재접속 후 운영자가 조종권과 임무 재개를 다시 요청한다. 기체가 오프라인이어도 저장된 영상은 조회할 수 있다. |
| `hn_gateway` | Python 웹 API와 ROS 어댑터. 관찰자와 조종 세션을 구분한다. 허용한 요청만 전달하며 조종 세션의 실제 응답을 감시한다. | 브라우저나 게이트웨이 단절 시 허가가 만료된다. 서버 단독으로 앱 heartbeat를 연장하지 않는다. |
| `hn_patrol` | Python·rclpy. 순수 로직 `queue`, `energy`, `route`, `inspection`과 Nav2·저장 어댑터. 하나의 이벤트 처리 루프가 큐, 실행 단계, 승인, 결과를 갱신한다. | 실행 허가 갱신이 끊기면 정지한다. 재기동 시 이전 작업을 보류하고 실제 상태를 대조한다. |
| `hn_motion_guard` | C++·rclcpp. 상태 유효성, 세션, 모드, 정지 우선순위를 검사한다. 제어권과 최종 속도를 단독으로 결정한다. 실기에서는 보행 목표에도 같은 허가와 관절 한계를 적용한다. | 기동값은 이동 금지다. 출력이 끊기면 보행 수신기와 장치 계층이 각각 명령을 만료시킨다. |
| `hn_device` | C++·rclcpp. 장치 상태를 수집하고 보드·축 매핑, 명령 유효성, 단위와 모드 변환을 검사한다. 실기 MCU로 구동 요청을 보내는 유일한 Jetson 프로세스다. | 기동·재접속 시 기존 명령을 폐기한다. 관측이 끊기면 유효성을 내린다. 프로세스가 멎으면 MCU가 자체 시계로 명령을 만료시킨다. |

`hn_patrol`이 임무의 진행 상태를 소유하고 `hn_motion_guard`가 지금 움직여도 되는지를 결정한다.
예를 들어 운영자가 직접 우회할 때 임무는 `HELD`이고 제어권은 `TELEOP`일 수 있다.
지도·에너지 계산·점검·보고서는 처음에는 임무 프로세스의 모듈로 둔다. 배터리 원본과 계측 유효성은 `hn_device`가 제공한다. 제어 루프와 저장 작업을 분리하기 위해
기록 파일과 PDF 생성은 비동기로 처리한다.

기체 밖의 웹과 Jetson의 네 프로세스는 접촉기를 직접 제어하지 않는다. STM32 펌웨어는 축별 응답과 명령 수명을 독립 감시한다.
또한 NC1이 접촉기 코일을 끊는 물리 경로는 Jetson·STM32의 실행 여부에 의존하지 않는다. 차단 결과는 별도로 측정한다.

### 프로세스 사이의 계약

아래는 [기존 SW 계약](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/docs/interfaces/sw-contract.md)에서
남길 부분과 새로 합의할 부분이다. `/sw/` 이름은 제안이며 정찬원 님의 세 정의와 구분한다.

| 송신 → 수신 | 전달할 내용 | 기존 IF와의 관계 |
| --- | --- | --- |
| 게이트웨이 → 임무 | 경로·승인·예약·조회 요청과 요청 ID, 버전. 응답이 늦어도 같은 ID로 재조회 | IF-01·13·18·19의 서비스와 이벤트를 활용한다. 큐 변경은 별도 버전 검사 서비스로 추가한다. |
| 게이트웨이 → 이동 허가 | `/sw/app/heartbeat`, `/sw/control/teleop`, 모드 요청과 즉시 정지 요청 | IF-02. 기존 `TeleopCmd`에는 제어권 세대와 순번이 없다. 세션 식별을 보강한 입력을 사용한다. |
| 임무 → 이동 허가 | `/sw/mission/permit`에 실행 ID·시도·활성 구간·승인 판본·통로 검사 결과·순번을 넣어 갱신한다. 보류 시 즉시 철회한다. | IF-03·15. Nav2 목표는 임무 실행기만 보낸다. `ExecuteMission`과 Nav2가 중복 실행을 소유하지 않게 한다. |
| 이동 허가 → 임무·게이트웨이 | `/sw/control/state`, `/sw/safety/verdict`, `/sw/safety/hazard`, `/sw/state/robot`. 모드별 허용·실측 정지·차단 사유·측정 유효성을 제공한다. | IF-04~06·09~11·22·26·27. 선택 명령은 프로세스 내부 값으로 둔다. 보행 상태 원본은 유지한다. |
| 보행 → 이동 허가 → 장치 | 실기에서는 관절 목표에 현재 허가·원본 시각·기체 한계를 검사하고, 통과한 명령만 `hn_device`에 전달한다. | IF-20·21 제안. 현행 SIM 내부 경로와 구분한다. 세대·순번·만료를 표현할 보강이 필요하다. |
| 장치 ↔ MCU | 구동 요청, 해당 요청의 처리 결과, 축별 피드백, 고장, 전원 관측을 분리한다. BENCH는 수신 전용이다. | [IF-12 시험안](../../firmware/hn_link/README.md)은 EE 검토 전이다. [장치별 데이터 경계](./device-integration.md)를 따른다. |
| 장치 → 이동 허가·보행·임무 | 장치 연결·비상정지·전원·관절·IMU·배터리의 값, 출처, 시각, 유효성. 긴급 고장은 통합 상태를 기다리지 않고 직접 수신한다. | IF-07·08·23. 모의 신호는 출처를 표시하고, 실기 관측이 비어 있으면 미확인으로 둔다. |
| 지도·점검 → 임무 → 기록 | 지도 묶음과 버전, 시도별 촬영·판정, 중복 제거한 사건과 실행 ID | IF-14·16·17·24·25. `RegisterMap`, `InspectionDetection`은 AI팀 합의 전이다. 대상 재방문을 구분할 필드가 필요하다. |

허가와 조종 입력은 최근 한 건만 사용하고 재접속 시 재생하지 않는다. 상태는 최신 스냅샷을,
사건은 저장된 순번 이후의 내역을 제공한다. 웹으로는 승인된 업무 명령과 표시용 데이터만 전달한다.

## 3. 승인한 동선을 실행하는 방법

### 지도와 경로

1. [v3 지도 묶음](https://github.com/HyperNova26/hypernova-robot/tree/77df714/sim_scenes/pair360_v3/nav2)의 `map.yaml`, `map.png`, `keepout_mask.yaml`, `keepout_mask.png`를 함께 읽는다. 참조 이미지, 해상도, 원점, 크기, 좌표계와 마스크 극성을 검사한다.
2. 정렬한 파일명·내용 해시와 프레임, 통행 규칙, 점검·충전 지점 버전을 묶어 `map_version`을 만든다. 추가 제한층은 실행 대상별로 식별한다. SIM은 `sim_nogo`와 [비용지도 반영 검사](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_nav2_sim/hn_nav2_sim/bringup.py#L95-L140)까지 통과해야 한다. 3D 표시용 점군은 별도로 관리한다.
3. 원본 선, 방문 순서, 필수점, 허용 통로, 지점별 도착 반경·방향·점검 대상, 귀환점과 허용된 충전소 접근 경로를 저장한다. 도로 밖·미확인·충돌 위험 구간만 보정하고 변경 위치와 사유를 보여 준다. 필수점에 접근할 수 없으면 그 지점에서 승인을 막는다.
4. 운영자는 `route_id + revision + map_version`에 묶인 실제 동선과 자동 귀환 범위를 승인한다. 변경 시 새 판본을 만들고 이전 판본으로 시작·재개하지 못하게 한다. 기존 `Route.waypoints`에 없는 선과 통로 정보는 임무 저장소가 보존한다.

웹 데모의 축소 격자와 클릭 위치는 m 단위 `pair360_map`으로 변환한다.
경로 검증에는 원본 0.1 m 격자, 몸체 점유 범위와 안전 여유를 사용한다. 점의 중심만 빈 칸이어도 몸체가 금지 영역에 닿으면 거부한다.

### Nav2 호출

단일 목표 접속 시험에는 기존 `NavigateToPose`를 쓴다. 승인 순찰에서는 구간별로
[ComputePathToPose](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/ComputePathToPose.action)로 후보를 받고
[FollowPath](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/FollowPath.action)에 통과한 경로만 전달하는 방식을 제안한다.
M5는 승인 단계에서 자체 격자 A*로 경로를 보정하고 SIM에서는 승인 구간을 `FollowPath`로 전달한다.
M9는 이 방식으로 캠퍼스 비용지도를 대조한다. 우회로를 새로 제안할 때는 회전을 위해 가능한 곳에 0.40 m의 여유를 더 둔다.
승인 후에는 현재 선분과 다음 선분만 사용해 진행 순서를 추적한다. `ComputePathToPose` 후보 채택은 후속 시험에 남아 있다.

- 원본의 통과 가능 구간을 유지하고, 잘라낸 구간 양 끝에만 보정안을 연결한다. 교차로는 진행 순번을 함께 대조한다. 다른 길로 질러가거나 필수점을 건너뛰는 후보는 폐기한다.
- 이동 중에는 현재 몸체와 다음 이동의 예상 점유 범위가 승인 통로와 통행 가능 구역 안에 있는지 검사한다. 통로 이탈 전에 차단할 만큼 제동 여유를 확보할 수 없으면 속도를 제한하거나 출발을 막는다.
- 차단 시 속도 허가를 회수한 뒤 추종을 취소한다. 같은 통로의 일시 장애물은 정해진 대기·재시도 한도 안에서 처리한다. 통로 밖 우회는 새 판본 승인 후에만 가능하다. `/plan`은 표시와 진단에 사용한다.
- [현행 설정](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_nav2_sim/config/nav2_params.yaml#L228-L237)은 경유점 실패 뒤에도 진행할 수 있다. 필수점 실패 시 다음 구간을 발행하지 않는다. Nav2 성공 뒤에도 지점별 거리·방향·실측 정지 조건을 직접 확인한다.

## 4. 이동 허가와 안전 경계

### 속도 명령

기준 데모와 통합 SIM을 함께 실행하지 않는다. 통합 SIM은 Nav2 주행 후보를 `/cmd_vel_nav`로 받고 복구 출력을 `/cmd_vel_recovery`로 격리한다.
`guard_monitor`가 발행한 `/sim/guard/assessment`와 유효한 제어권을 확인한 `hn_motion_guard`만 `/cmd_vel`을 발행한다.
수신부는 `/sim/m5/decision`과 원래 속도·세대·기한을 대조한다. 화면용 진단은 허가 근거에서 제외한다.

1. 운용 프로필에서는 승인된 임무 실행기만 Nav2 동작을 호출할 수 있게 접근을 제한한다. RViz 목표 도구와 임의 ROS 쓰기를 차단한다. 예상 밖 발행자나 목표가 있으면 이동을 허가하지 않는다.
2. 전환 시 이전 출처를 먼저 닫고 입력 버퍼를 비운다. 기존 목표의 취소·정지와 새 소유자·새 입력을 확인하기 전에는 0만 출력한다. Teleop은 버튼을 놓았다가 다시 눌러야 한다.
3. `Twist`에는 생성 시각과 목표 ID가 없다. 수신 시각만으로 이전 목표의 지연 명령을 판별할 수 없다. 통합 시 이전 발행 경로를 종료·격리하고 새 세션의 입력만 받는지 시험한다. 이를 보장할 수 없으면 발행 측에 실행 세대·순번·시각을 포함하는 어댑터를 추가하기 전까지 해당 전환을 막는다.
4. 매 주기 모드와 출처 일치, 허가 만료, 수치 유한성, 물리 범위, 자세·장치·위치 상태를 확인한다. `PAUSED`, `ERROR`, 초기화 중, 알 수 없는 상태에서는 `stop=false`도 차단한다. 이동 금지가 최우선이다.
5. 기체가 정지했는지는 최신 `/odom.twist`의 수평 선속도와 실제 회전속도가 연속으로 기준 아래에 있는지 확인한다. 측정이 끊기면 누적 시간을 초기화하고 ‘정지 확인 불가’로 알린다. `STANDING`, 동작 취소 응답, 속도 명령 0만으로 완료하지 않는다.

### 상태와 시간

| 판단 | 제안하는 초기 시험값 | 만료·실패 시 동작 |
| --- | --- | --- |
| 이동 판단 | 50 Hz, 출력은 최신 1개만 사용 | 다음 주기에도 이전 허가를 재검사한다. 출력이 멎으면 하위 수신기에서 독립 차단한다. |
| 수동 입력과 Nav2 후보 | 각각 수신 후 200 ms. 수동 버튼 해제는 즉시 | 해당 출처의 속도를 0으로 한다. 수동은 새 누름이 필요하다. Nav2 목표가 진행 중인데 입력이 계속 없으면 보류한다. |
| 운용 앱과 임무 실행기 | 조종 세션 2 Hz·1.5초 만료, Auto 실행 허가 10 Hz·300 ms 만료 | 해당 제어권을 회수한다. 앱 단절은 Auto에도 적용한다. |
| 보행·위치 | 보행 300 ms, 위치 상태와 위치 측정 각각 300 ms | 보행 입력 이상은 공통 차단, 위치 이상은 Auto 차단. 위치를 잃었을 때의 제한 Teleop은 검증 전 비활성이다. |
| 안정 정지 | 실측 속도 유효 기한 200 ms. 선속도 0.02 m/s 미만과 회전 0.05 rad/s 미만이 0.5초 지속 | 정지 미확인 중 다음 작업·제어권을 부여하지 않는다. |
| 정체 | 전진·횡이동 요구 크기 0.1 m/s 이상, 실측 0.02 m/s 미만이 3초 지속 | 정체 원인을 표시하고 임무를 보류한다. 단순 회전·점검 대기는 제외한다. |

위 수치는 SIM 시험의 시작값이다. 실기 허용 기한은 통신 지연·제동 거리·보행 안정성 측정 후 정한다.
기준 SimNav의 수신 만료는 0.5초다. M7 순찰 SIM에서는 `GuardedSimNav`가 원래 `Twist`와 `/sim/m5/decision`을 함께 받는다.
같은 호스트의 단조 시계로 원본 허가가 끝나는 즉시 속도를 0으로 판정한다. 허가 기간은 최대 80 ms이며, 자세 보간과 실제 정지는 따로 관측한다. 상위 노드가 죽은 경우를 포함해 마지막 출력부터 실측 정지까지 시간을 잰다.

- 수신 만료는 단조 시계로 감시한다. 센서 원시 시각은 같은 시간축에서 역순·정체를 확인한다. 보행 heartbeat가 오래된 측정을 반복해도 정상으로 되돌리지 않는다.
- SIM의 `/clock` 정지·역행, 재기동, 늦게 구독해 받은 보관 상태는 새 관측을 받을 때까지 이동 허가를 무효화한다. 예약 시각과 센서 시각을 혼용하지 않는다.
- 원본 상태 코드를 보존하고 이름 기준으로 별도 사유를 만든다. `LocomotionStatus.severity=3`은 STALE이며 [현재 Hazard](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_interfaces/msg/Hazard.msg#L21-L24)의 3은 CRITICAL이다. 숫자를 복사하지 않는다.
- 위치 상태 중 AUTO에 허용할 값은 `TRACKING`뿐이다. 보행은 최신 `STANDING` 또는 `WALKING`에서만 이동 후보를 평가한다. `TILTING`, `FALLEN`, `STALE_INPUT`, 예약 코드 `SLIPPING`과 미정의 값은 차단하고 원인을 구분한다.

### 실기 구동

SIM의 [보행 러너](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/policies/route_walk/runner.py#L93-L112)는 프로세스 안에서 목표각을 만든다.
[Isaac Lab](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/policies/route_walk/play_isaaclab.py#L417-L420)은 `last_action`을 사용한다.
`/ai/policy/joint_targets`가 이미 발행된다고 가정하지 않는다. 실제 최종 적용 지점에서 검증한 값과 피드백을 기록한다.

**SW팀이 기체별 [관절 운용 한계](./hyper-joint-limits.md)를 지정하고 변경을 승인한다.** AI팀은 그 판본을 학습과 정책 검증에 적용한다.
REAL에서 `hn_motion_guard`는 현재 제어권에서 나온 관절 목표만 승인한다. `hn_device`는 12축의 이름·순서 변환·단위·한계·원본 시각과 허가를 다시 검사한다.
임무가 허가돼도 장치가 명령을 거부할 수 있다. 장치가 준비됐다는 이유로 임무나 속도 권한이 생기지 않는다.

정상 정지는 보행부가 감속한 뒤 몸체 정지를 확인한다. 물리 E-stop에서는 모터 토크가 사라질 수 있어 자세 유지에 의존할 수 없다.
NC2 입력, 접촉기 개방, 후단 전압, 몸체 정지의 확인 여부를 각각 표시한다. 물리 해제나 통신 복구만으로 출발할 수 없다.
[장치별 차단과 복귀 조건](./device-integration.md) 및 [실물 안전 지침](../operations/safety.md)을 따른다.

## 5. 외부 요청과 내부 소유권

아래 이름은 업무별 API 제안이다. 로컬 중계기의 MOCK과 SIM은 `/v1/operator`와 `/v1/robot` 두 WSS 연결로 같은 업무 요청을 전달한다.
웹은 허용된 업무 요청만 보낸다. ROS 토픽명, 경로 파일명, 모터 명령을 임의로 지정할 수 없다.

| 요청 | 필수 식별자와 처리 | 응답 및 재처리 |
| --- | --- | --- |
| `POST /routes`, `POST /routes/{id}/approve` | 원본 동선·지도 버전 제출, 보정 비교 후 특정 판본 승인 | 차단 구간·사유 또는 승인된 판본. 수정 시 이전 승인 무효 |
| `POST /queue`, `PATCH /queue` | 승인 판본·예약·반복 조건 또는 대기 항목 순서, `expected_queue_version` | 최신 목록과 새 버전. 버전 충돌은 새로고침 후 재요청 |
| `POST /runs/{id}/commands` | 시작·보류·재개·취소·귀환에 현재 실행 ID와 판본을 대조 | 접수, 실행, 완료, 거부를 구분하고 진행은 스트림으로 전달 |
| `POST /stop` | 게이트웨이가 즉시 이동 허가를 회수하도록 요청하고 실행기에 통지 | DB나 큐 버전 응답을 기다리지 않는다. 정지 요청과 실측 확인을 따로 표시 |
| `WS /control` | 조종 세션·제어권 세대·증가 순번·버튼·속도·입력 시각 | 연결 유지와 이동 입력을 별도로 만료시킨다. 이전 세대·역순 입력은 폐기 |
| `GET /snapshot`, `WS /events`, `POST /events/{id}/ack` | 스냅샷의 마지막 순번 이후 누락 사건을 재전송하고 운영자 확인을 기록 | 중복 사건을 합친다. 확인은 안전 해제나 이동 요청이 아니다. |
| `GET /runs/{id}/report` | 실행별 점검·이벤트·기록 파일 참조 | 미방문과 도착 미확인, 자료 누락을 구분해 화면과 PDF에 표시 |

변경 요청에는 인증된 사용자·세션과 `request_id`를 둔다. 같은 요청의 재전송은 기존 결과를 돌려주고,
같은 ID로 다른 내용을 보내면 거부한다. 수동 연속 입력은 세대와 순번으로 검증한다. 진단용 기록은 구동 입력으로 재생할 수 없다.
정지는 중복돼도 계속 적용한다.

## 6. 관제와 점검 결과

- 웹 데모의 시작 애니메이션은 모델 전방과 이동 방향을 맞춘다. 추적 화면에는 몸체 주변 3 m 감지 범위 전체와 바깥 지도·다음 경로가 함께 보여야 한다. 감지 표시 범위, 렌더링 시야, 센서의 실제 유효 범위는 별도 설정이다.
- 정지한 점검 지점에서 방향을 확인하고 `run_id + waypoint_id + target_id + attempt`로 촬영과 판정을 묶는다. 지연 결과는 해당 시도에만 기록한다. 불명확한 결과를 정상으로 처리하지 않는다.
- 점검은 미방문·도착 미확인·확인 완료로 구분한다. 확인된 결과가 이상이면 사건을 별도로 만들고 시각·위치·출처·증거·운영자 확인 이력을 남긴다. 모의 사건임을 표시한다.
- 기록에는 승인 경로와 실제 궤적, 제어권 전환, 안전 판정, 기체·SW·펌웨어·지도·보정값 버전, 최종 명령과 피드백을 연결한다. 사건 시점 영상과 상태를 함께 재생하고 재생 중에도 실시간 경보와 실행 대상을 표시한다.
- 실행 대상과 보드 판본을 화면에 고정 표시한다. 진단·기록 재생 화면은 읽기 전용이다.

## 7. 실행 환경과 개발 순서

한 번 기동할 때 한 환경만 선택한다. 환경별로 ROS 도메인·프로세스 접근 권한·저장 경로를 분리한다.
실행 중 프로필 전환, 구성 불일치 시 다른 환경으로의 자동 전환, 시험 데이터의 실기 구동 경로 유입을 막는다.

| 환경 | 장치와 허용 범위 | 진입 조건 |
| --- | --- | --- |
| `MOCK` | 가상 시계, 가상 MCU, 가짜 보행 수신기·충전기로 판정과 저장을 시험한다. 실기 장치를 열 수 없다. | M5 웹 관제에서 v3 격자와 마스크, 대기열·충전·점검·SQLite 기록을 시험했다. M3의 가상 MCU는 별도 그래프다. |
| `SIM` | 한 시뮬레이터의 보행·Nav2·지도·가상 충전을 연결한다. 실물 CAN과 모터에 접근할 수 없다. | 평면 주행과 12축 MuJoCo 결과를 구분한다. 단거리 순찰에는 후진을 허용하고 장거리 시험에는 선회 우선 설정을 쓴다. |
| `BENCH` | 지정한 다리의 Hip·Thigh·Calf 3축과 전원·고장을 관측한다. 구동 송신, 임무 큐 실행, Nav2와 Teleop을 열지 않는다. | [L3 단일 다리 진단](./m46-l3-observer.md#단일-다리-3축-진단)은 가상 보드의 수신만 검증했다. 12축 주행 자격을 부여하지 않는다. |
| `REAL` | 검증한 4개 버스와 12축 전체를 요구한다. 한 축이라도 빠지면 보행을 막는다. 충전은 현장 인계 방식이다. | M6의 독립 차단·단계별 실물 시험을 통과한 구성만 운용한다. |

현행 [RunTarget](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_interfaces/msg/RunTarget.msg)에 `BENCH`가 없다.
기존 MOCK=0, SIM=1, REAL=2를 유지하고 BENCH를 별도 값으로 추가하는 안을 제안한다. 합의 전에는 격리된 전용 진단 화면에서만 BENCH를 표시한다.
이전 수신기는 알 수 없는 환경에서 명령을 차단해야 한다.

**M1 상태·안전 모델 → M2 통신 계약 → M3 가상 MCU → M4 단일 다리 관측과 M5 순찰 통합 병행 → M6 실물 구동 검증** 순으로 진행한다.
실물 장비가 늦어져도 M5와 M6 모의 시험은 진행할 수 있다. M6 실물 시험 진입에는 M4·M5 기록이 모두 필요하다. 이후의 모의 시험과 L3 관측 결과만으로 실물 구동을 승인할 수 없다.
구체적인 산출물과 합격 조건은 [개발 순서와 인수 시험](./patrol-acceptance.md)에 모은다.

## 구현 이력 찾아보기

각 문서에 적힌 보드, 정책, 지도와 시험 결과는 해당 시점의 조합에만 적용한다.

| 기능 | 당시 구현과 시험 |
| --- | --- |
| 장치 계약과 순찰 기초 | [M1](../../ros_pkgs/hn_motion_guard/README.md) · [M2](../../ros_pkgs/hn_device_protocol/README.md) · [M3](../../ros_pkgs/hn_device/README.md) · [M4](../../ros_pkgs/hn_device/BENCH.md) · [M5](../../ros_pkgs/hn_patrol/README.md) · [M6](../../tools/m6_sim/README.md) · [M7](./m7-simulation.md) |
| 웹·Nav2·지형과 보행 | [M8](./m8-web-nav2.md) · [M9](./m9-campus-nav2.md) · [M10](./m10-campus-gait.md) · [M11](./m11-campus-stress.md) · [M12](./m12-gait-reliability.md) · [M13](./m13-robustness.md) |
| 접지·도착·선회·Fast DDS | [M14](./m14-contact-timing.md) · [M15](./m15-arrival.md) · [M16](./m16-turn.md) · [M17](./m17-refine.md) · [M18](./m18-fastdds.md) · [M19](./m19-freshness.md) · [12축 범위](./m18-joint-ranges.md) |
| 예약·정책·가상 모터와 정지 | [M20](./m20-queue.md) · [M21](./m21-policy.md) · [M22](./m22-motor-bus.md) · [M23](./m23-closed-loop.md) · [M23.1](./m23-1-safe-stop.md) |
| 관제·센서·기체 지지 | [M24](./m24-web-patrol.md) · [M25](./m25-sensor-patrol.md) · [M26](./m26-integrated-patrol.md) · [M27](./m27-acceptance.md) · [M27.1](./m27-1-fault-support.md) |
| MCU와 부분 고장 | [M28](./m28-mcu-runtime.md) · [M29](./m29-board-sim.md) · [M30](./m30-fault-stop.md) · [M31](./m31-partial-stop.md) |
| 통합 순찰과 정책 교체 | [M32](./m32-system-integration.md) · [M33](./m33-patrol-operations.md) · [M34](./m34-hardware-readiness.md) · [M35](./m35-policy-integration.md) · [M36](./m36-integrated-patrol.md) · [M37](./m37-fault-stop.md) |
| 계층 분리와 인수 평가 | [M38](./m38-hyper-contracts.md) · [M39](./m39-layer-separation.md) · [M40](./m40-patrol-stability.md) · [M41](./m41-final-acceptance.md) · [M42](./m42-position-recovery.md) · [M43](./m43-device-readiness.md) |
