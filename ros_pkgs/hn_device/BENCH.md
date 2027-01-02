<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M4 · 단일 다리 수신 전용 시뮬레이션

2026-12-30 · ROS 2 Jazzy · [인수 조건](../../docs/architecture/patrol-acceptance.md) · [IF-12 v1](../../firmware/hn_link/README.md)

`bench_observer`는 HYPER v1 한 대에서 지정한 다리 하나의 Hip·Thigh·Calf와 보드 상태를 관측합니다.
앱은 MCU에 어떤 프레임도 보내지 않습니다. 기동·단절·재연결 시에도 정지 요청, heartbeat, 센서 조회를 보내지 않습니다.
이 시험은 가상 MCU의 자발적인 상태 보고를 전제로 합니다. 실제 CAN FD, RS-485와 모터 전원은 사용하지 않습니다.

## M43 보드별 수신 환경

[보드별 패키지 검증](../../docs/architecture/l3-receiver.md#pcbar7-수신-회귀)은 관측기만 빌드합니다.
`observation`은 현재 관측 품질을, `hazards`와 `first_hazard`, `first_hazard_ms`는 같은 프로세스에서 누적한 위험과 최초 감지 시각을 나타냅니다.
`STOPPED`나 `OBSERVED`일 때도 `body_support=UNKNOWN`이며 `motion_allowed`와 `restart_allowed`는 항상 거짓입니다.

## 실행

저장소 루트에서 아래 명령 중 하나를 실행합니다. 두 번째 명령은 첫 번째의 장애 시험을 포함합니다.

~~~bash
bash ros_pkgs/hn_device/test/verify_sim.sh --bench
bash ros_pkgs/hn_device/test/verify_sim.sh --bench --physics
~~~

[공통 빌드 환경](./README.md#실행-방법)에서 실행합니다. `--physics`는 MuJoCo 3.12.0, NumPy, PyYAML과 가중치 변환용 PyTorch가 필요합니다.
PyTorch가 다른 환경에 있으면 `HN_ACTOR_PYTHON`으로 실행 파일을 지정합니다.
기본 로컬 ROS 도메인은 51부터 66까지입니다. 다른 로봇이나 브리지와 분리한 환경에서 시작 번호를 `ROS_DOMAIN_ID`로 바꿀 수 있습니다.

- [실행 스크립트](./test/verify_sim.sh)가 첫 줄에 임시 작업 경로를 출력합니다. 빌드와 시험 출력은 그 아래에 둡니다.
- [가상 MCU](./test/bench_fixture.py)는 PCBA·R7 각각에서 FL·FR·RL·RR을 한 다리씩 시험합니다.
  Python에서 바이트와 CRC를 작성하고 수신 측은 기존 C 코덱과 [M2 관측 처리](../hn_device_protocol/src/telemetry.cpp)를 사용합니다.
- [통합 시험](./test/bench_graph.py)은 각 실행에서 관측기 하나만 띄웁니다. M3의 제어권 발급기, 보행기, 명령 어댑터와 가상 구동 MCU를 시작하지 않습니다.
  임무 큐, Nav2, Teleop도 실행하지 않습니다. 시험기가 가상 요청과 재생 신호를 발행하고 구독자 수와 송신 프레임 수를 검사합니다.
- `reports/faults_R7_FL.csv`처럼 시험·보드·다리별로 CSV가 생성됩니다. 같은 이름의 JSON은 판정 요약, 로그는 `.log`입니다.
  물리 시험의 접두사는 `physics_`입니다. 관측기는 기록 파일을 새로 만들 수 없거나 쓰기에 실패하면 종료합니다.

## 관측 경로

| 구분 | 인터페이스 | 처리 |
| --- | --- | --- |
| 유일한 입력 | `/sim/m4/rx` · [BenchFrame](../hn_sim_interfaces/msg/BenchFrame.msg) · reliable, 깊이 64 | `bench_mcu` 발행자 한 개와 수신 GID, 출처·판본·다리, IF-12 식별과 CRC를 확인합니다. |
| 유일한 ROS 진단 출력 | `/sim/m4/diagnostics` · `diagnostic_msgs/DiagnosticArray` · reliable, 깊이 64 | 수신할 때마다, 그리고 입력이 없어도 20 ms마다 상태와 경과 시간을 갱신합니다. |
| 로컬 기록 | `record_path` · CSV | 시작, 수신, 거부, 주기별 상태를 저장합니다. 입력 CAN ID·길이·원본 바이트, 캡처 시각과 수신 판정을 남깁니다. |

[관측기](./src/bench_observer.cpp)는 `run_id`, `board`, `leg`, `source`, `record_path`를 기동 때 고정합니다.
`SIM_MCU`는 합성 시험입니다. `MUJOCO`는 [보행 기록](../hn_device_protocol/test/physics_trace.py)에서 지정한 세 축의 **측정각과 측정 각속도**만 가져옵니다.
토크·온도·상태·전원은 합성값입니다. 원본 목표각은 BENCH에 전달되지 않습니다.
`sim-if12-v1`은 모의 펌웨어 식별자입니다. 출처·다리·펌웨어·호스트 캡처 시각은 시뮬레이션용 바깥 메시지에만 있으며 기존 IF-12 바이트 규약과 공용 RunTarget은 그대로입니다.
발행자 대조는 로컬 시험 격리 수단입니다. 송신자 인증 기능은 없습니다.

### 읽는 방법

- `link`는 첫 STATUS 전 `WAITING`, 유효 세션에서 `CONNECTED`, STATUS가 300 ms 이상 끊기면 `LOST`입니다.
  동일한 세대의 재전송으로 복구되지 않습니다. 새 세대 STATUS를 받은 뒤 이전 각도와 IMU를 비우고 관측을 다시 시작합니다.
  새 부팅이나 세대가 먼저 관측되거나 발행자가 사라지거나 교체되면 이전 세션의 정지 확인도 폐기합니다.
- `hip.state`, `thigh.state`, `calf.state`, `imu.state`는 각각 처음부터 값이 없으면 `UNAVAILABLE`, 유효하면 `VALID`,
  관측 후 유효 비트가 꺼지거나 축 고장이 있으면 `INVALID`, 마지막 관측이 만료되면 `STALE`입니다.
  유효하지 않은 각도·속도·토크·온도는 빈칸입니다. 다른 두 축이나 STATUS만으로 누락된 축을 갱신하지 않습니다.
- `mcu_ms`는 장치 측 측정 시각입니다. `captured_ms`와 `rx_ms`는 같은 호스트의 단조 시계로 기록한 캡처·수신 시각입니다.
  `age_ms`는 캡처 이후 경과 시간입니다. MCU 측정 지연을 캡처 시점에 추정하고 ROS 대기 시간을 포함해 120 ms에 도달하면 최신값으로 쓰지 않습니다.
- `stop`은 최신 STATUS와 세 축의 유효한 실측 속도가 모두 있을 때만 계산합니다.
  절댓값이 모두 0.02 rad/s 이하면 `STOPPED`, 하나라도 크면 `MOVING`, 판단 근거가 모자라면 `UNKNOWN`입니다.
  이 값은 그 시점에 관측한 세 축만 설명합니다. 실기 제동이나 보행 준비를 승인하지 않습니다.
- `estop`, `contactor`, `bus_volts`, `battery_fraction`은 따로 표시합니다. 유효하지 않으면 빈칸입니다.
  `estop_latched`, `faults_latched`와 축별 `fault_latched`는 프로세스가 유지되는 동안 재연결 후에도 감지 기록을 보존합니다.
  수신 전용 시험에서 명령 수락·적용 이력이 발견되면 `unexpected_activity`를 기록합니다.

시간과 속도 임계값, 모터 주소와 보정은 모두 시뮬레이션 시험값입니다. 실제 전송 지연이나 정지 성능은 측정하지 않았습니다.

## 검증 결과

2026-12-30 기준 [C++ 단위 시험](./test/test_bench.cpp) 16개를 통과했습니다.
MCU에서 이미 90 ms 지연된 관측이 ROS에서 100 ms 더 대기한 경우, STATUS는 유효하더라도 해당 축은 오래됨으로 판정했습니다.
첫 STATUS의 수락·적용 순번이 모순될 때 그 안의 비상정지와 고장 증거도 보존했습니다.

| ROS 2 시나리오 | 조합 수 | 조합당 입력과 확인 사항 |
| --- | ---: | --- |
| 합성 장애 시험 | 8 | 32프레임 중 잘못된 입력 15건 거부. 축 누락, 만료, IMU 중단, 전원 미확인, 비상정지, 단절, 세대 교체와 동명 발행자 교체 검사 |
| MuJoCo 재생 | 8 | 50 Hz × 4초의 STATUS 200개와 단일 다리 FB 200개. 매 스텝 3축의 각도·각속도와 원본을 대조 |

16개 시나리오에서 총 3,456프레임을 수신해 의도적으로 넣은 이상 입력 120건을 거부했습니다.
수신 메시지별 진단과 CSV 행이 모든 열에서 일치했습니다. ROS 그래프를 3,592회 확인했고 기동부터 종료까지 MCU 방향으로 보낸 프레임은 **0건**이었습니다.
MuJoCo 재생의 4,800개 축 표본에서 최대 오차는 각도 0.000499362 rad, 각속도 0.000499850 rad/s로 각각 양자화 반 스텝 이내였습니다.

이 시험의 합격 범위는 시뮬레이션 안에서의 관측·기록·송신 차단입니다.
실제 STM32가 조회 없이 상태를 보고하는지, CAN FD 배선과 실물 모터 전원이 격리됐는지는 별도로 확인해야 합니다.
현재 단일 모터 시험 펌웨어의 `read`는 FOC를 전송하므로 이 시험에 사용하지 않습니다.

## M34 · Jetson과 STM32 수신 전용 시험

아래 명령은 빈 디렉터리에 시뮬레이션 전용 실행 파일과 Cortex-M4 수신 객체를 생성합니다.
Linux, ROS 2 Jazzy의 메시지 생성 도구, colcon, CMake, C11·C++17, ARM GCC와 binutils가 필요합니다.
`44c6847`의 인터페이스 및 GO 디코더를 추출합니다. ROS 노드나 실제 장치, 네트워크를 열지 않습니다.

~~~bash
out=$(mktemp -d)
bash ros_pkgs/hn_device/test/verify_m34_bench.sh "$out"
~~~

M32의 정상 연속 순찰 또는 M33 조종 시험에서 만든 R7 버스 기록도 재생할 수 있습니다.
`R7_BUS`에는 해당 실행의 `bus.jsonl.gz` 경로를 지정합니다.

~~~bash
out=$(mktemp -d)
bash ros_pkgs/hn_device/test/verify_m34_bench.sh "$out" "$R7_BUS"
(cd "$out" && sha256sum -c captures.sha256)
~~~

- [Jetson 수신부](./src/bench_rx.cpp)는 원래 캡처 시각과 수신 서비스의 기동 번호, 표준 CAN FD 형식과 DLC 15, IF-12 신원·CRC 및 선택한 다리를 확인합니다.
  단절이나 시계 역행, MCU 재부팅과 새 세대가 확인되면 이전 관측을 폐기합니다. 새 프로세스가 시작되면 기동 전 캡처나 이전 서비스의 기록을 현재 표본으로 쓸 수 없습니다.
- [STM32 수신부](../../firmware/hn_control/m34_bench/hn_bench_rx.c)는 선택한 포트의 완전한 16바이트 모의 DMA 수신 결과만 해석합니다.
  [PCBA·R7 시험 설정](./test/m34_bench/profiles.json)에서 네 포트 순서가 하나라도 틀리거나 4 Mbps·1 MHz 모의 시계, 수신 전용·출력 격리 조건이 다르면 시작을 거부합니다.
  DMA 오류 또는 수신 시계 역행 후에는 해당 인스턴스의 수신을 막습니다. GO 응답은 자체 순번이 없으므로 캡처 시각과 기동 번호는 가상 수신기가 별도로 부여합니다.
- [가상 버스 시험](./test/m34_bench/verify.py)은 기동, 통신 단절, 관측 만료, 재시작과 오구성 34건을 확인합니다.
  각 명령은 표준 입력에서만 읽고 출력은 한 이벤트당 정해진 진단 한 줄로 제한합니다. 명령·제어 프레임을 주입해도 수신 기록을 갱신할 수 없습니다.
  일반 실행과 ASan·UBSan 재생이 일치해야 합니다. 출력 기록과 최종 링크 심벌을 대조해 모의 버스 송신이 0건이고 송신·구동 함수가 포함되지 않았는지 확인합니다.
- R7 기록에서는 상태 하나를 독립적인 네 단일 다리 관측기에 전달합니다. 원본 모터 응답의 각도·속도·토크·온도·고장을 IF-12 피드백과 축마다 대조합니다.
  원본 주행의 명령 수락·적용 이력은 `unexpected_activity`로 표시합니다. 수신 전용 시험은 과거에 전송된 명령을 재송신하지 않습니다.
- `bench.json`에는 보드별 판정과 입력 해시, `captures/`에는 원본 수신 입력과 진단, `arm/passive.o`에는 Cortex-M4용 재배치 가능 객체가 남습니다.
  플래시용 부팅·복구 이미지, 실물 핀과 DMA 배치, 실제 버스의 무송신 및 전원 격리, 기체 지지와 재출발 허가는 검증하지 않습니다.
