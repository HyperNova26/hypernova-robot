<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# 캠퍼스 순찰 시나리오와 장애 대응

2027-01-02 · HYPER v1 한 대 · 로컬 MOCK·SIM · [시스템 구성](./single-robot-patrol.md)

**재시작하면 임무와 방문 이력은 남고, 이전 이동 허가는 사라진다.**
[순찰 엔진의 현장 인계 설정](../../ros_pkgs/hn_patrol/hn_patrol/attended.py)에서는 충전 전후의 잔량이 달라도 현장 기록만으로 출발할 수 없다.
장치 상태를 새로 확인하고 기체, 큐, 원래 임무를 순서대로 다시 승인해야 한다. 사전 충전과 중도 충전에 같은 절차를 적용한다.

## 시나리오별 판정

`816d67a` 이후 코드 정리 시점에 전정대 단거리와 조기 귀환을 다시 실행했다. 장거리는 이전 실행의 결과다.
세 경로는 같은 지도에서 출발하지만 임무와 귀환 방법이 다르다. 모든 결과는 로컬 MOCK·SIM에 한정한다.

| 시험 | 관측한 동작 | 판정 |
| --- | --- | --- |
| 전정대 단거리 · L3_SIM | W1 점검 → 통로 차단 → 수동 조종과 정지 → 우회 재승인 → W2 → HOME. 다음 예약 전 가상 충전 후 W3 → HOME | 두 임무 모두 `SUCCEEDED`. 재기동 2회에서 이전 이동 허가 복원 0건 |
| 수동 개입 후 조기 귀환 · L3_SIM과 로컬 WSS | W1 이후 승인 없는 요청은 `RETURN_APPROVAL_REQUIRED`. 별도 귀환안 승인 후 충전소에서 정지 | `CANCELED / EARLY_RETURN`. 원래 계획의 W2·HOME은 미방문, 다음 예약은 대기, 큐는 `HELD` |
| 전정대 예시 코스와 도서관 왕복 · L3_SIM과 로컬 WSS · `1fa37e0` | 첫 임무와 선충전 완료. 두 번째 임무에서 도서관 W1·W2를 점검하고 귀환 선회 중 진행 부족 | `HELD / NAV_FAILED`. 보류 후 139주기 동안 추가 이동 명령 0건. 도서관 왕복 미완주 |

[단거리 설정](../../ros_pkgs/hn_patrol/test/planar_world.py)은 후진을 허용한다. 전정대 W2에서 몸체 방향을 유지하고 충전소로 돌아올 수 있다.
[장거리 실행기](../../tools/m48_sim/route12.py)는 먼저 선회한다. 도서관 W2에서 보류 직전 49주기의 승인값과 전달값이 일치했지만
평균 회전 명령은 0.573 rad/s, 모의 몸통의 평균 각속도는 0.027 rad/s였다. 이 관측만으로 정책·지형·접지 중 원인을 확정할 수 없다.

전정대 재실행은 기동과 종료를 포함해 4,972주기였다. 두 임무의 [관절 기록](./simulation-guide.md#임무별-12축-기록과-재생)은
각각 3,513주기와 959주기이며, 버스 원본과 대조한 53,664개 축 표본이 일치했다. 조기 귀환은 별도 실행으로 994주기를 기록했고 누락은 없었다.
위 수치는 정리 전 기준 실행의 결과다. 주기 수는 실행 시간에 따라 달라진다.

### 단거리와 조기 귀환 재현

[환경 준비와 단거리 명령](./simulation-guide.md#전정대-단거리부터-재현하기)을 따른다. 별도 조기 귀환 시험은 첫 터미널에서 새 SIM을 기동한다.

~~~bash
ROS_DOMAIN_ID=61 bash ros_pkgs/hn_patrol/test/verify_sim.sh --board L3_SIM --m36 --serve --port 8836
~~~

`HYPER SIM` 주소가 출력되면 다른 터미널에서 [귀환 시험](../../ros_pkgs/hn_gateway/test/reviewed_return_trial.py)을 실행한다.
관제 화면에서 먼저 승인하거나 큐를 조작하지 않는다. 로컬 WSS 시험용 Python 환경이 필요하다.

~~~bash
out=$(mktemp -d)
export PYTHONPATH="$PWD/ros_pkgs/hn_gateway:$PWD/ros_pkgs/hn_patrol:$PWD/ros_pkgs/hn_patrol/test${PYTHONPATH:+:$PYTHONPATH}"
"${HN_CLOUD_PYTHON:-${HN_ACTOR_PYTHON:-python3}}" -B ros_pkgs/hn_gateway/test/reviewed_return_trial.py \
  --url http://127.0.0.1:8836 --output "$out/return.json"
~~~

`return.json`에서 `passed`, `denial`, `outcome`, `missed`와 `blackbox.dropped`를 확인한다.
시험 후 첫 터미널에서 Ctrl+C로 종료한다. [장거리 실행과 관제 결과 확인](#원격-관제와-대표-경로-실행)은 따로 진행한다.

## 기능별 시험 선택

지도·정책·환경 설정은 [시뮬레이션 준비](./simulation-guide.md#2-통합-시험-준비)를 따른다.
저장소 루트에서 `bash ros_pkgs/hn_patrol/test/verify_sim.sh` 뒤에 아래 옵션을 하나씩 붙인다.
이전 실행 기록을 재생할 수 있도록 명령 이름과 결과 필드는 유지한다.

| 기능 | 선택 옵션 | 확인할 동작 |
| --- | --- | --- |
| 단일 기체와 지도 | `--mock`, `--web`, `--campus` | 1개 큐와 1개 제어권, 승인 경로와 v3 지도·keepout 동시 적용, 웹과 Nav2의 취소·재개 |
| 보행과 장애물 | `--physics`, `--gait`, `--gait-stress`, `--gait-repeat` | 평면 SIM과 12축을 구분한다. 보행 한계 차단, 통로 이탈, 횡단체와 복합 장애 후 목표 상태를 확인한다. |
| 접촉·회전·자세 | `--gait-robust`, `--gait-timing`, `--gait-settle`, `--gait-turn`, `--gait-refine` | 마찰·추가 하중·센서 잡음·명령 지연, 정지 자세, 선회 후 전진, 접촉 형상과 관절 한계를 검사한다. |
| 통신과 입력 만료 | `--gait-fastdds`, `--gait-fresh` | 동기·비동기 발행 자원과 지연, 상태 정체·원래 허가 기한, 같은 세대의 재출발 차단 |
| 예약과 충전 | `--gait-queue`, `--m24`, `--m32` | 전정대·도서관 순서, 다음 임무와 귀환에 필요한 전력에 10%p 추가, 선충전·중도 충전·정체 보류 |
| 센서와 점검 | `--m25`, `--m26`, `--m33` | 3 m 모의 LiDAR·주행거리계와 점검 관측, 영상 정체, 수동 인계와 연결 단절, CRC 오류 |
| 운영 인수 | `--m27`, `--m34`, `--m41` | F01~F20 근거, 반복 순찰·예외, 재기동과 보고서 대조. 과거 실행의 누적 결과를 이번 실행과 구분한다. |
| 정책과 제어 경계 | `--m35`, `--m36`, `--m38`, `--m39`, `--m40` | 정책 교체, 12축 관측, 세션과 기한, 우회와 방향 반전, 고장 후 기체 지지 |
| 위치와 원격 복구 | `--m42`, `--m48` | 위치와 남은 경로를 따로 승인한다. 기준점 불일치, 관제 단절·권한 회수 시 정지하고 자동 재출발을 차단한다. |

[실행기 세부 옵션](../../ros_pkgs/hn_patrol/README.md#재현-시험)과 [모터·펌웨어 시험](./firmware-system-acceptance.md#고장-유형별-재현)을 참고한다.
실제 주행 시험과 구분해 결과를 보관한다.

## 관측과 진행 허가

### 위치 입력과 근접 장애물 감시

[위치 입력](../../ros_pkgs/hn_patrol/hn_patrol/localization.py)의 기준은 지도 판본이 일치하는 `pair360_map`의
`trunk` 자세(x·y는 m, yaw는 rad)다. 시각은 같은 모의 시계의 나노초이며 현재 적분 시점과 일치해야 한다.
비동기 데이터는 생산자가 먼저 그 시점으로 정렬한다. 과거 결과에 새 시각을 붙여서는 안 된다.
최초 위치를 받기 전에는 대기한다. 추적 실패, 유효하지 않은 지도·자세, 예측과 0.2 m 또는 0.2 rad 초과 차이,
마지막 유효 입력에서 300 ms 이상 경과하면 위치 상실 상태를 유지한다. 새 표본만으로 이동을 재개하지 않는다.

[12축 캠퍼스 시험](../../ros_pkgs/hn_patrol/test/m36_plant.py)은 10 Hz 모의 거리 스캔과 50 Hz 주행거리계·자이로로
위치를 추정한다. 위치 정합에 쓰는 거리 상한 12 m는 이번 SIM의 가정이다.
장애물 감시와 경로 차단 판정에는 같은 스캔을 3 m로 제한해 전달한다.
기체 참값은 모의 센서 생성과 사후 오차 판정에만 사용한다.
[위치 복구 시험](../../ros_pkgs/hn_patrol/test/m42_plant.py)은 일반 순찰과 같은 위치 추정기와 관제 경로에 입력 단절 또는 불일치만 주입한다.
[복구 절차](./patrol-execution.md#6-위치-유실과-재승인)는 정지 후 새 위치와 측량 기준점·3 m 벽 관측을 대조한다.
기준점이 없는 곳에서는 재개할 수 없다. 새 위치 확인과 남은 경로 승인은 각각 별도로 받아야 한다.

[v3 회귀시험](../../tools/m48_sim/test_campus_position.py)은 이전 주행 기록 없이 두 기본 경로를 다시 계산한다.
두 추정기에 같은 편향을 포함한 주행거리계와 같은 근접 구간을 제공한다. 3 m 비교군은 기준물 없이 5 m가 지나 위치를 잃었다.
보강한 경로에 독립 입력을 사용하면 32,634주기, 스캔 6,527회 동안 추적이 유지됐다. 기준 경로를 따라 센서를 움직인 시험으로,
Nav2 주행, 실제 도착 여부와 충전은 별도로 판정한다.

첫 12축 재시험에서는 과거 위치 상실 지점을 통과했지만 14,371주기에 도서관행 길가의 고정 장애물이
정지 구역에 들어왔다. 제어는 정지했고 이후 134주기 동안 추가 이동이 없었다.
[새 경로 제안](../../ros_pkgs/hn_patrol/hn_patrol/route.py)에서는 [실시간 감시](../../ros_pkgs/hn_patrol/hn_patrol/obstacle.py)와
동일한 전후 1.05 m, 좌우 0.70 m를 사용한다. 회전까지 포함한 직사각형의 외접 반경과 격자 오차만큼
지도상 물체에서 떨어진 경로를 우선 탐색한다. 금지층과 지형 제외층은 계속 통과를 막되 거리 센서의 벽으로 취급하지 않는다.
추가 여유를 낼 수 없는 좁은 길에서는 기존 기체 통과 검사를 유지하며 실제 거리 입력의 정지 권한은 그대로다.
기존 승인 경로를 바꾸지 않는다. 바뀐 경로는 새로 제안·승인한다.

### 운용 중 보류와 재출발

- [관제](../../runtime/cloud/README.md)의 느린 조회와 일반 명령을 분리했다. STOP·키 해제·조종권 회수는 대기 중인
  일반 명령을 기다리지 않는다. 일시적인 녹화 조회 실패는 해당 프레임을 건너뛴다.
  비용지도가 만료돼도 STOP을 처리하며 장애물 해제와 재출발에는 유효한 비용지도가 필요하다.
- [복귀 경로 재검토](../../ros_pkgs/hn_patrol/hn_patrol/corridor.py)는 일반 순찰, 조기 귀환, 충전소 이동을 구분한다.
  승인과 실제 발급 사이에 목표, 지도, 경로, 위치, 차단 구역이나 10%p 예비분을 포함한 에너지 조건이 달라지면 보류한다.
  재기동 시 이전 승인을 재사용할 수 없다. 충전소에 이미 도착한 기체의 충전 재시도는 이동을 허가하지 않는다.
- [제어 주기](../../ros_pkgs/hn_patrol/test/receive_cadence.py)는 최초 정렬 후 단조 시계에서 보호기 발행 구간별로
  한 번만 속도를 읽는다. 이전 주기가 밀려 다음 구간에서 이미 읽었다면 그 구간의 예정 호출을 건너뛰고 횟수를 센다.
  동일한 순번이나 불일치하는 이동 입력은 계속 정지 사유다. 재조회, 기한 갱신과 승인 하한 변경은 없다.

### 측정 유효성과 지지 상태

[측정 범위](../../policies/hn_policy/limits.py)는 명령 한계와 분리했다. 모의 모델의 관절별 위치, 속도, 토크와
두 측정 사이 가능한 이동량을 GO·IF-12 반올림 오차까지 포함해 검사한다.
[모의 MCU](../../firmware/hn_control/src/hn_control.c)는 축별 송신 간격,
[호스트](../../runtime/hn_runtime/observation.py)는 같은 장치 세션의 측정 간격을 사용한다.
20 ms 예시에서 601 mrad까지 허용하고 602 mrad부터 거부한다. 이는 모의 모델의 속도 상한 30 rad/s에 따른 값이다.
범위를 벗어나면 마지막 정상 측정을 유지하고 새 일반 구동을 막는다.
제동 응답, 자체 지지 확인과 보조 지지 요청은 각각 기록한다. 제동 응답을 하중 지지 증거로 사용하지 않는다.

## Fast DDS와 제어 주기

[공통 SIM 설정](../../tools/fastdds_sim.sh)을 M3·M4 가상 장치, 순찰·캠퍼스 비용지도, M6 모의 시험에서 ROS 환경을 불러온 뒤 적용한다.
각 실행은 별도 도메인에서 한 대로 제한한다. 원격 탐색 서버, 추가 피어, 외부 XML과 수송 설정을 상속하지 않는다.
`rmw_fastrtps_cpp`, `LOCALHOST`, `RMW_FASTRTPS_USE_QOS_FROM_XML=0`, `SKIP_DEFAULT_XML=1`을 공통으로 쓴다.

[ROS 2 Jazzy의 Fast DDS RMW 설명](https://github.com/ros2/rmw_fastrtps/blob/jazzy/README.md)에 따라
`RMW_FASTRTPS_PUBLICATION_MODE`를 동기(`SYNCHRONOUS`) 또는 비동기(`ASYNCHRONOUS`)로 지정한다.
동기는 호출 스레드에서 보내고 비동기는 큐를 거쳐 별도 스레드에서 보낸다. 시험은 프로세스를 새로 시작해 방식을 바꾼다.

[시작 검사](../../ros_pkgs/hn_patrol/test/fastdds_trial.py)는 호스트의 실제 RMW와 호스트·자식 프로세스 11개의 로드된 라이브러리를 확인한다.
시험 호스트에서 확인한 라이브러리는 `libfastrtps.so.2.14.7`, `librmw_fastrtps_cpp.so`다.
다음 다섯 토픽에서 지정된 단일 발행자와 `RELIABLE`, `VOLATILE`을 확인한다. 발견 정보만으로 내부 송신 스레드의 실행 시점까지 확인할 수는 없다.

| 발행 노드 | 토픽 |
| --- | --- |
| `hn_motion_guard` | `/cmd_vel`, `/sim/m5/decision` |
| `guard_monitor` | `/sim/guard/robot_state`, `/sim/guard/diagnostics` |
| `hn_patrol` | `/sim/m5/request` |

### 수신 처리와 50 Hz 제어 주기 분리

M36·M42와 이를 사용하는 M48의 12축 SIM에 적용했다. 기동 중 지도와 정지 상태를 확인한 뒤
[순찰 전용 실행기](../../ros_pkgs/hn_patrol/hn_patrol/sim_receive.py)가 ROS 콜백을 처리한다.
이전 시험 기체와 기동 준비 구간에서는 기존 동기 처리를 유지한다.

- [주기 설정](../../ros_pkgs/hn_patrol/test/receive_cadence.py)은 정지 상태에서 관찰한 보호기 발행 시각을 기준으로
  두 발행 사이의 중간 시점에 한 번만 맞춘다. 이후 단조 시계에서 20 ms씩 진행한다. 이미 지난 주기는 건너뛰고 횟수를 센다.
  [관제 처리](../../ros_pkgs/hn_gateway/hn_gateway/server.py)도 같은 예정 시각까지 요청을 받으며 이동 철회 요청을 먼저 처리한다.
- [제어 루프](../../ros_pkgs/hn_patrol/test/planar_world.py)는 매 주기 시작에 수신함을 한 번 교체한다.
  잠금을 푼 뒤 도착 순서대로 결과를 적용한다. 적용 중 새로 받은 값은 다음 주기로 넘긴다.
  순찰 상태, 목표, 취소와 DB 변경은 계속 제어 스레드가 맡는다. 수신함은 최대 128건이다.
- [지도 처리](../../ros_pkgs/hn_patrol/hn_patrol/campus_guard.py)는 수신 스레드가 사본을 검증하고 충돌 검사 배열을 준비한다.
  제어 스레드는 발행자, 시각 역행, 재전송과 현재 신선도를 확인한 뒤 적용한다.
  메시지의 원래 시각과 수신 시각을 보존하므로 검증과 인계에 걸린 시간도 유효기간에 포함된다.
- [속도 수신기](../../ros_pkgs/hn_patrol/hn_patrol/guarded_sim_nav.py)는 순찰 수신함과 독립적으로 철회를 처리한다.
  14 ms 경과 시 재조회하던 조건과 최대 8 ms 대기를 제거했다. 제어 스레드는 새 허가를 기다리지 않는다.
  이동 중 이미 사용한 순번이나 서로 맞지 않는 두 이동 입력을 만나면 `MOTION_INPUT_GAP`으로 정지한다.
  0 명령과 철회는 그대로 정지로 처리한다. 재사용 금지, 원래 기한, 최종 승인 잠금, 최소 잔여 23 ms를 유지했다.
- 수신함 초과, 콜백 예외, 실행기 비정상 종료는 `SIM_RECEIVER_FAULT`로 잠근다.
  표본을 읽고 전송하기 전에 수신 실패를 발견해도 최종 승인을 거절한다.
  수신이 끊겨 정지 피드백이 없으면 정상 정지를 확인한 것으로 처리하지 않는다.

`timing.json`의 `cadence`에는 계측 중 건너뛴 주기, 최대 시작 지연, 인계 건수와 수신 실패 주기 수가 남는다.
`input_stop`은 이동 승인 검사에 들어가기 전에 발생한 첫 수신 장애를 별도로 남긴다.
입력 확인 간격은 20 ms에 건너뛴 시간과 두 주기 사이의 시작 지연, 인계, 입력 준비, 속도 읽기, 승인 검사 진입 시간의 차이를 더한 값이다.
호스트의 스레드 스케줄링과 Python 실행 지연은 여전히 영향을 준다.

### 제어 루프와 상태 기록의 분리

위의 수치는 분리 전 실행에서 얻었다. 지금은 [대표 경로](../../tools/m48_sim/route12.py)와
[50 Hz 제어 기록](../../ros_pkgs/hn_patrol/test/sensor_plant.py)이 같은 [기록기](../../ros_pkgs/hn_patrol/test/sim_recorder.py)를 쓴다.
제어 루프는 한 주기의 값을 복사해 순서대로 넘긴다. 별도로 기동한 Python 프로세스가 JSON 변환, 파일 쓰기와 진행 상황 출력을 맡는다.
기록기는 로봇이나 관제 앱 객체를 받지 않고 ROS 그래프에 참여하지 않는다.

- 대표 경로는 상태가 바뀌거나 25주기가 지날 때 [공통 관측값](../../ros_pkgs/hn_gateway/hn_gateway/patrol_gateway.py)을 한 번 읽는다.
  기존과 같은 내비게이션 상태, 적용 속도, 센서와 기체 관측을 남긴다. 지도 경로, 최근 이벤트 100건, 궤적 2,000점을 다시 조회하지 않는다.
  상태 기록을 위해 조종 티켓을 발급하거나 카메라를 읽지 않는다. 모의 정답 좌표는 시험 실행기에서만 추가한다.
- 원격 순찰 회귀의 `ticks.jsonl`은 50 Hz 전 주기를 보존한다. `route12.jsonl`은 상태 변화와 주기 표본을 보존한다.
  임무·이벤트의 SQLite 트랜잭션, 제어권, 상태 유효성, 정지 판정은 기존 경로에서 처리한다.
  당시에는 가비지 수집 설정, 속도 입력 대기 시간과 23 ms 승인 기준을 변경하지 않았다.
- 대기열 한도는 128건이다. 대기열이 차면 기록 실패를 유지하며 제어 루프가 저장 완료를 기다리거나 누락된 기록을 다시 보내지 않는다.
  정지 처리 후에만 남은 기록을 기다린다. 순서, 마지막 인덱스, 파일 닫기와 기록 건수 확인이 모두 성공해야 최종 파일 이름을 만든다.
  누락·저장 오류·비정상 종료가 발생하면 시험을 실패로 처리한다. `.partial` 파일은 인수 근거로 사용할 수 없다.
- `route12.json`의 `recording`은 전송 건수와 누락 여부를, `timing.json`의 `recording`은 표본 복사와 큐 전달의 소요 시간 및 가비지 수집과 겹친 시간을 나타낸다.
  분리 후 `motion_max_ms.record`는 이동 요청이 있었던 주기에서 제어 루프가 기록을 넘기는 데 쓴 시간이다. 기록 프로세스의 디스크 처리 시간은 포함하지 않는다.

## 독립 재기동 시험

| 중단한 대상 | 시험한 시점과 방법 | 확인한 동작 |
| --- | --- | --- |
| [관제 게이트웨이](../../ros_pkgs/hn_gateway/test/test_operator_handoff.py) | 순찰 프로세스를 유지하고 자동 운행 또는 키 입력 중 관제 객체를 교체했다. | 새 조종권 발급 전에 기존 명령을 철회했다. 이전 관제의 대기 요청, 지연된 키 입력과 뒤늦은 종료 처리가 새 조종권에 영향을 주지 않았다. |
| [로컬 WSS 중계기와 가상 로봇](../../runtime/cloud/test_relay_restart.py) | 두 임무를 등록하고 이동 중 한 프로세스만 강제 종료했다. 두 방향을 따로 검사했다. | 같은 DB와 실행 ID, 두 항목이 유지됐다. 이전 토큰·화면 응답·영상 접근권은 거절했다. 새 세션의 명시적 재개 후 시도 번호가 1 증가했다. |
| [순찰 저장 프로세스](../../tools/m48_sim/crash.py) | 운행 중, 정지 응답 대기 중, 위치 확인 직후, 중도 충전 인계 중에 SQLite 쓰기 도중 종료했다. 각 DB를 별도 프로세스에서 두 번 복구했다. | 확정한 요청과 방문 이력은 보존하고 미확정 요청은 롤백했다. 재기동 8회에 목표 복원과 이전 도착 응답 수락은 0건이었다. 정지 대기는 새 정지 관측까지 유지했다. |
| [정책 실행 프로세스와 R7 가상 MCU](../../tools/m48_sim/device.py) | 보행 명령 중 또는 자세 유지 중 한쪽만 강제 종료했다. 호스트 소실 시 기한 직전과 만료 시점을 비교했다. MCU 재시작 후 기한이 남은 IF-12 원문을 새 로컬 허가 전후에 전달했다. | 4개 시나리오에서 중단 전 36주기, 가상 모터 명령·응답 432쌍을 확인했다. 이전 허가·명령 수락과 무승인 송신은 0건이었다. |

같은 관제 세션의 중복 요청에는 기존 응답을 돌려준다. 조종권을 새로 받으면 이전 세션의 출발·재개 성공 응답을 사용할 수 없다.
[관제 권한 시험](../../tools/m34_ops/verify.py)은 같은 요청의 세션 내 재조회와 만료 후 거절, 그 전후의 실행 ID와 시도 번호를 대조한다.
순찰 DB에서 이전 요청의 처리 이력을 조회해도 명령을 다시 실행하지 않는다.

[호스트 제어기](../../runtime/hn_runtime/supervisor.py)는 기동할 때 지정한 보드·설정·호스트 부팅 ID·MCU 부팅 ID·세대를
제어 입력, 자세 허가 및 [변환한 관절 피드백](../../runtime/hn_runtime/feedback.py)과 대조한다.
[가상 MCU](../../firmware/hn_control/test/loop_bridge.cpp)의 재시작 시험에서는 자동 기동을 끄고 각각 새 부팅 ID를 지정한다.
원래 IF-12와 모터 프레임 형식은 유지한다.

## 재현과 판정

[환경 준비](./simulation-guide.md) 후 저장소 루트에서 실행한다. 앞 두 시험에는 ROS·하드웨어·클라우드가 필요 없다.
세 번째 시험에는 캠퍼스 v3 자료가 필요하다. 전체 실행에서는 WSS 서버를 127.0.0.1에만 열고 Fast DDS도 로컬에서 실행한다.

~~~bash
out=$(mktemp -d)
python3 -B tools/m48_sim/charge.py --out "$out/charge.json"
python3 -B tools/m48_sim/crash.py --out "$out/crash.json"
python3 -B tools/m48_sim/campus.py --data "${HN_DATA_DIR:-$HOME/hypernova-data}" --out "$out/campus.json"
python3 -B tools/verify_sim.py --full --l3 --check
run="$out/run"
python3 -B tools/verify_sim.py --full --l3 --out "$run"
~~~

[결과 대조기](../../tools/m48_sim/evidence.py)가 `wss.log`, `crash.json`, `charge.json`, `campus.json`, `device.json`을 검사한다.
일반 가상 MCU와 ASan·UBSan 계측 빌드의 재기동 결과가 일치해야 한다. 요약은 `summary.json`의 `boundaries.restart`에서 확인한다.
검사 통과와 실물 인수는 별개다. 고장 시 기체 지지와 독립 위치 복구에 대한 기존 제한을 유지한다.

### 원격 관제와 대표 경로 실행

`--full`은 [M48 관제 검사](../../ros_pkgs/hn_patrol/test/verify_sim.sh)를 호출한다.
VP8 인코딩이 가능한 FFmpeg와 ffprobe가 필요하다. 단독 실행할 때는 아래 명령 중 하나를 선택한다.

~~~bash
bash ros_pkgs/hn_patrol/test/verify_sim.sh --m48
bash ros_pkgs/hn_patrol/test/verify_sim.sh --route12
bash ros_pkgs/hn_patrol/test/verify_sim.sh --route12 --remote
bash ros_pkgs/hn_patrol/test/verify_sim.sh --timing-probe
bash ros_pkgs/hn_patrol/test/verify_sim.sh --final-veto-probe deadline
bash ros_pkgs/hn_patrol/test/verify_sim.sh --final-veto-probe revoked
~~~

`--m48`에서는 정상과 장애 시나리오를 순서대로 실행한다. `--route12`는 대표 경로 두 건을 별도 실행하고 완주 실패 시 종료 코드 1을 돌려준다.
실패 시에도 출력된 작업 디렉터리의 `route12/route12.json`, `route12/route12.jsonl`과 `patrol.db`에 해당 시점까지의 관측과 보류 원인을 남긴다.
해당 기동의 최종 결과만 판정한다. 임무가 보류된 뒤의 이동 횟수는 `post_hold_motion`에서 확인한다.

`--route12 --remote`는 별도 프로세스의 [운영자](../../tools/m48_sim/route12_operator.py)가 로컬 WSS 중계기와 로봇 어댑터를 통해
경로 두 건을 저장·승인하고 5초 차이로 예약한 후 출발시킨다. 장거리 세 모드 모두 전정대 한 바퀴와 도서관 왕복,
같은 점검 표식, 초기 잔량 55%, 선회 우선 주행과 같은 속도 추정기를 사용한다. 단거리 `--m36`의 후진 허용 설정은 유지한다.

- `remote.json`에는 관제에서 받은 보고서와 통신 횟수가, `job-*/incident.webm`에는 사건별 영상이 남는다.
  모의 카메라 녹화의 실제 표본 누락 여부는 각 영상의 `complete`로 구분한다.
- `remote_verified`는 관제 수신 결과와 조회 시점 원장, 사건과 영상의 대응, 정지 및 보류 이후 추가 이동 여부를 검사한다.
  `passed`는 두 임무의 귀환과 충전, 방문, 예비 잔량 및 정지까지 모두 확인해야 참이다. 보류된 임무는 항상 미완주다.
- 장거리 모드는 ROS와 물리 모델을 준비한 뒤 초기 객체를 Python 순환 참조 검사에서 분리하고 종료 시 복원한다.
  운행 중 새로 만든 객체의 가비지 수집은 유지한다. `timing.json`의 `input_history`는 첫 입력 단절 직전부터 해당 주기까지 최대 64건을 따로 보존한다.

브라우저는 첫 터미널에서 `bash ros_pkgs/hn_patrol/test/verify_sim.sh --route12 --serve --port 18080`을 실행하고
두 번째 터미널에서 [12축 SIM 연결 절차](../../runtime/cloud/README.md)에 따라 `demo.py --sim-port 18080`을 사용한다.
로컬 시험 계정은 해당 데모 실행이 끝나면 폐기한다. [관찰자·운영자 화면 검사](../../runtime/cloud/check_sim_browser.py)는 Firefox와 geckodriver로 실행한다.
`--operator` 선택 시 새 SIM에서 키 해제·탭 전환·새로고침 뒤 정지와 재입력 차단을 확인한다.

### 장거리 관제 조회와 이동 허가

[관제 궤적 조회](../../ros_pkgs/hn_patrol/hn_patrol/engine.py)는 임무별로 최근 2,000점을 보관하고 SQLite에서 새로 확정된 점만 더한다.
스냅숏 간에는 변경할 수 없는 좌표 쌍을 공유한다. 임무가 바뀌면 초기화하고 트랜잭션 안에서 읽은 좌표는 캐시에 넣지 않는다.
상태 응답의 JSON 형식과 임무 보고서의 전체 궤적, 제어 입력의 1회 사용 규칙은 유지한다.

### 장시간 시험

장시간 검사는 기본 통합 시험과 독립적으로 실행한다. `run`은 `tools/verify_sim.py --full`에서 생성한 결과 폴더다.
가속 시험과 주기 시험에 같은 실행 파일을 제공한다. 실행 파일이 바뀌면 [대조기](../../tools/m48_sim/soak_audit.py)가 결과를 거부한다.

~~~bash
soak=$(mktemp -d)
bridge=("$run"/hn-m38.????????/hn-m22.????????/native/loop_bridge)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B tools/m48_sim/soak.py --bridge "${bridge[0]}" --seconds 7200 --out "$soak/fast.json" >"$soak/fast.jsonl"
python3 -B tools/m48_sim/soak.py --bridge "${bridge[0]}" --seconds 600 --paced --out "$soak/paced.json" >"$soak/paced.jsonl"
python3 -B tools/m48_sim/soak_audit.py --bridge "${bridge[0]}" --fast "$soak/fast.json" --paced "$soak/paced.json"
python3 -B tools/m48_sim/soak_monitor.py --out "$soak/wss-monitor.json" -- \
  "${HN_CLOUD_PYTHON:-${HN_ACTOR_PYTHON:-python3}}" -B tools/m48_sim/soak_wss.py --seconds 600 --out "$soak/wss.json"
~~~

- [제어 주기 검사](../../tools/m48_sim/soak.py)는 고정된 가상 센서 입력과 실제 호스트 제어기, 가상 MCU 및 모터 12개를 사용한다.
  2시간 모의 실행은 마이크로초 단위의 32비트 경계를 지난다. 10분 주기 실행은 한 주기의 처리 시간과 다음 주기까지의 실제 경과 시간을 따로 기록한다.
- [장시간 관제](../../tools/m48_sim/soak_wss.py)는 로컬 MOCK에서 임무 대기열과 재접속을 확인한다.
