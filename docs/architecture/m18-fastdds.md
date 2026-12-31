<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M18 · Fast DDS 발행 방식과 제어권 인계

2026-12-31 · HYPER v1 한 대 · ROS 2 Jazzy · localhost SIM · [시스템 설계](./single-robot-patrol.md) · [인수 기준](./patrol-acceptance.md)

**SIM 기본값은 Fast DDS 동기 발행으로 유지한다.** 두 가지 단거리 조건에서 동기 발행이 CPU를 덜 사용했고,
제어 주기와 수신 지연은 조건에 따라 순위가 바뀌었다. 비동기는 비교 시험에서만 선택한다. Zenoh 검토는 보류했다.

- [공통 제어 API와 조종권 인계](./m18-control-api.md)에 자동 주행 및 키 입력 경로와 장치 내부의 관절 명령 함수를 정리했다.
- [펌웨어팀 인계표](./m18-joint-ranges.md)와 [12축 JSON](./m18-joint-ranges.json)은 팀 v0.1 한계와 앞다리 연동식을 담는다. 실물 모터의 절대각과 보정값은 미확정이다.

## 적용 범위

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

## 주행 결과

[M17](./m17-refine.md)의 충돌 형상, 명령 수신, 회전 및 정지 검사를 유지했다. 모든 캠퍼스 주행은 4999 정책의 관절 목표를 보정한 비교용 SIM이다.
`combined13`과 `library`는 마찰계수 0.55, 적재 1 kg, 자이로 잡음 표준편차 0.03 rad/s, 시드 13, 판정 수신 후 지연 20 ms를 사용했다.

| 조건 | 동기 | 비동기 | 판정 |
| --- | --- | --- | --- |
| 20 ms 지연 | 2회 완주 | 2회 완주 | 순차 비교 가능 |
| 복합 조건 최초 | 2회 완주 | 1회 완주, 1회 보류 | 전체 묶음 실패, 성능 집계 제외 |
| 복합 조건 재시험 | 2회 완주 | 2회 완주 | 빌드와 시간 분리, 순차 비교 가능 |
| 도서관 왕복 | 270.52 m, 잔량 16.00% | 270.44 m, 잔량 17.01% | 병렬로 한 쌍만 확인 |
| 120 ms 지연 | 3회 허가 만료로 정지 | 3회 허가 만료로 정지 | 진단 한 쌍과 순차 두 쌍, 재출발 없음 |

도서관 귀환 위치 오차는 동기 8.0 cm, 비동기 10.0 cm였고 자체 접촉은 두 주행 모두 없었다.
원본 관절 목표는 각각 38,228회 중 37,986회와 37,849회 중 37,639회 한계를 벗어났다. 원본 정책과 실물 주행은 미승인이다.

**복합 조건 최초 비동기 2회차**는 8.66 m 주행 후 귀환 중 `STATE_STALE`로 보류됐다.
보류 판정 시점의 이동 판정 나이는 132.63 ms였다. 이 주기에 이미 적용한 전진 속도는 0.45 m/s였으며 다음 주기부터 입력은 0이었다.
보류 후 3.06초 동안 재출발하지 않았고 위치 변화는 3.89 cm였다. 빌드가 겹친 기록이며 발행 방식만으로 원인을 설명할 수 없다.
이 실패는 재시험과 분리해 남겼다. 120 ms 주입 시험은 `MOTION_LEASE_EXPIRED`가 확인된 주기에 즉시 0을 적용한 별도 결과다.

## 발행 방식별 측정

각 조건에서 동기 → 비동기 → 비동기 → 동기 순서로 실행했다. 아래는 방식별 두 실행의 중앙값이다.
P99는 실행마다 먼저 구했다. 두 조건 모두 논리 CPU 0·7·8·15에서 시험했으며 다른 CPU에서 수행한 작업과 호스트 자원을 공유한다.

| 조건 | 발행 | 평균 CPU 사용 코어 | 최대 스레드 수 | 최대 PSS MiB | 수신 시점 나이 P99 ms | 제어 주기 P99 ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 20 ms | 동기 | 0.827 | 206 | 1,066.1 | 1.311 | 20.802 |
| 20 ms | 비동기 | 0.857 | 220 | 1,064.6 | 0.873 | 20.857 |
| 복합 재시험 | 동기 | 0.825 | 206 | 1,093.1 | 1.005 | 20.894 |
| 복합 재시험 | 비동기 | 0.851 | 220 | 1,068.5 | 1.127 | 20.819 |

[계측기](../../ros_pkgs/hn_patrol/test/fastdds_resources.py)는 임무 전후와 1초 간격으로 Linux `/proc`을 읽는다.
호스트의 물리·정책 연산과 계측기, Nav2·안전 판정 등을 합산한 값이다. 1.0 코어는 논리 CPU 한 개의 연속 사용량이다.
PSS는 공유 메모리를 비례 배분한다. RSS와 PSS의 최댓값은 표본에서 관측한 최댓값으로, 표본 사이의 순간 피크는 놓칠 수 있다.

수신 시점 나이는 활성 이동 판정의 발급 시각부터 수신 콜백까지의 경과 시간이다. 인위적인 지연은 이 시점 뒤에 넣는다.
스케줄링과 콜백 대기가 포함되고 발급 시각은 정수 ms이므로 1 ms 미만의 차이로 통신 성능 우위를 판단하기 어렵다.
[기록 검사기](../../ros_pkgs/hn_patrol/test/fastdds_audit.py)는 원래 주행 기준, 실행 순서·중복·도메인, 라이브러리, CPU 집합과 측정 구간을 확인한다.
같은 조건에서 두 쌍 이상 전부 통과하고 측정 구간이 서로 겹치지 않을 때만 위와 같이 비교한다. 이 결과를 Jetson 전력이나 무선망 성능으로 환산하지 않는다.

## 회귀시험과 남은 제한

- 캠퍼스 시험 20회 중 13회 완주, 6회 계획된 허가 만료 정지, 1회 예상 밖 보류였다. 물리 재생은 이 20회의 800 Hz 관측 1,812,176단계와 일치했다.
  실패를 재현한 기록도 포함한다. 재생은 저장된 속도로 계산한 물리·제어 결과의 일치를 확인하며 ROS 통신을 다시 실행하지 않는다.
- 가상 MCU에서 응답이 허가보다 먼저 처리되면 정상 응답도 철회하는 문제가 있었다. 첫 시험은 22/24, 진단 로그를 추가한 시험은 20/24였다.
  [선행 응답 한 건의 처리](./m18-control-api.md#두-토픽의-수신-순서)를 적용한 뒤 24개 시나리오를 두 차례 모두 통과했다.
  독립 허가 도착 후 매칭한 응답은 1차 4건, 2차 2건이었다. M1~M3 패키지 시험 127건, 관절 범위 검사기 시험 27건도 통과했다.
- 순찰·게이트웨이 회귀시험 922건을 통과했다. Nav2 경로 취소 후 세대 3에서 S 후진, 세대 4에서 W 전진을 각각 0.20 m/s로 확인했다.
  두 번 모두 키 해제 후 실측 정지했고, 이전 세대 입력과 인계 직후 누른 채인 키는 차단했다. 웹 키 조작은 MOCK에서만 허용한다.
- [M6 모의 시험](../../tools/m6_sim/README.md)의 전원·축·인계·정지·ROS 133개 시나리오는 기대 판정과 일치했다.
  원본 4999 정책은 전진 400회 중 395회, 회전 400회 중 392회 한계를 벗어났다. 두 경우 모두 영속도 요청 후 5초 안에 안정 정지를 확인하지 못했다.
  AI팀 재학습과 실물 계측은 진행하지 않았다.

## 재현

[순찰 패키지 환경](../../ros_pkgs/hn_patrol/README.md#재현-시험)과 [캠퍼스 준비](./m10-campus-gait.md#재현)를 따른다.
아래는 순차 재현 예시다. 매번 전용 로컬 도메인을 확보하고 3D 지형·격자·통행 금지 마스크와 고정 정책 자료를 함께 사용한다.

~~~bash
test_dir=ros_pkgs/hn_patrol/test
bash "$test_dir/verify_sim.sh" --mock
ROS_DOMAIN_ID=60 bash ros_pkgs/hn_device/test/verify_sim.sh --physics
ROS_DOMAIN_ID=86 bash "$test_dir/verify_sim.sh" --physics
ROS_DOMAIN_ID=94 bash tools/m6_sim/verify_sim.sh --full
ROS_DOMAIN_ID=20 bash "$test_dir/verify_campus.sh"
ROS_DOMAIN_ID=30 bash "$test_dir/verify_sim.sh" --gait-fastdds delay20 2
ROS_DOMAIN_ID=34 bash "$test_dir/verify_sim.sh" --gait-fastdds combined13 2
ROS_DOMAIN_ID=38 bash "$test_dir/verify_sim.sh" --gait-fastdds delay120 2
ROS_DOMAIN_ID=42 bash "$test_dir/verify_sim.sh" --gait-fastdds library 1
~~~

조건 기본값은 `delay20`, 쌍 수는 기본 2, 허용 범위는 1~4다. 한 쌍마다 도메인이 두 개 필요하다.
출력된 빌드 경로를 `RUNS`로 두면 다음과 같이 저장된 네 회차를 재검사할 수 있다.
`fastdds.json`은 전체 판정, 각 폴더의 `resources.json`은 프로세스 표본이며 `result.json`, `mission.json`, `trace.npz`와 함께 보존한다.

~~~bash
python3 -B "$test_dir/fastdds_audit.py" --name delay20 "$RUNS"/delay20-{sync-1,async-1,async-2,sync-2}
export PYTHONPATH="$RUNS/policies/route_walk:$RUNS/ros_pkgs/hn_robot_state:$PWD/ros_pkgs/hn_patrol:$PWD/tools:${PYTHONPATH:-}"
python3 -B "$test_dir/library_replay.py" --root "$RUNS" --data "${HN_DATA_DIR:-$HOME/hypernova-data}" \
  --recording "$RUNS/delay20-sync-1"
~~~

지도 출처는 PAIR360 (Kim et al., IEEE RA-L 2024, ODbL 1.0)과 팀 촬영본(2026-11-15)이다.
