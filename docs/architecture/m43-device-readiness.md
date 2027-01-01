<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M43 · 실물 연동 준비와 수신 전용 검증

2027-01-01 · HYPER v1 한 대 · [장치 경계](./device-integration.md) · [인수 기준](./firmware-system-acceptance.md)

**PCBA와 R7 중 한 구성만 선택한다.** 보드별 Cortex-M4 수신 객체와 ROS 2 관측기를 한 묶음으로 검사한다.
실행 환경은 x86_64 Linux, ROS 2 Jazzy와 Fast DDS다. 실물에 전원을 넣거나 장치를 열지 않았다.
이번 결과로 [M41](./m41-final-acceptance.md)의 F15 기체 지지 판정이나 [M42](./m42-position-recovery.md)의 위치 복구 범위가 바뀌지 않는다.

## 1. 배선과 실행 경계

| 설정 | 보드·구성 ID | FL · FR · RL · RR 수신 포트 | RX 핀 순서 |
| --- | --- | --- | --- |
| [PCBA](../../firmware/hn_control/m43_pins/pcba.json) | `0x81` · `0x50434201` | USART2 · USART3 · UART4 · UART5 | PA3 · PB11 · PC11 · PD2 |
| [R7](../../firmware/hn_control/m43_pins/r7.json) | `0x82` · `0x52370001` | UART4 · USART1 · USART3 · UART5 | PC11 · PC5 · PB11 · PD2 |

- [핀 생성기](../../firmware/hn_control/m43_pins/generate.py)는 두 설계 자료의 출처와 판본, 핀 중복·예약, TX·RX·DE, FDCAN2, 출력 허가선과 계측 항목을 검사한다.
  [펌웨어 매핑](../../firmware/hn_link/src/mapping.c)의 보드 ID·구성 ID와 양방향 포트 변환을 C로 대조한다.
  배선 변경 시 해당 JSON과 검토한 지문을 같이 갱신한다. 논리 다리 순서와 IF-12 v1은 유지한다.
- PCBA의 PA0는 모터 전압, PB1은 전원 상태 입력이다. R7의 PA0는 동기화용 예약 핀이다.
  두 구성 모두 비상정지와 접촉기 개방의 실측 핀은 미확인 값 `255`다. R7의 PA11 예약만으로 비상정지를 측정했다고 간주할 수 없다.
- [STM32 수신부](../../firmware/hn_control/m43_arm/passive.c)는 `hn_m43_open`과 `hn_m43_dma`만 공개한다.
  매번 열기 전에 이전 네 수신 경로를 모두 무효화한다. 잘못된 보드·핀 판본·포트, 재사용한 수신 세대, 출력 허가나 격리 조건 불일치는 거부한다.
  4 Mbps·1 MHz 모의 시계에서 16바이트 응답을 해석한다. 모터 고장도 관측 결과에 남긴다.
- [관측기 전용 빌드](../../runtime/jetson/build.sh)는 `HN_BENCH_ONLY=ON`으로 정책·구동 노드를 제외한다.
  최종 실행 파일에서 IF-12 디코더가 남고 명령 인코더와 적용 경로가 빠졌는지 검사한다.
  [실행기](../../runtime/jetson/observe.py)는 로컬 전용 Fast DDS 환경을 새로 만들고 같은 사용자의 동시 실행을 막는다.
  가상 MCU의 `/sim/m4/rx`만 구독한다. 출력은 `/sim/m4/diagnostics`와 새 CSV 파일이다.

## 2. 진단 해석

[진단 코드](../../ros_pkgs/hn_device/include/hn_device/bench_diagnostics.hpp)는 관측 품질과 고장 이력을 별도 필드로 기록한다.

| 필드 | 의미 |
| --- | --- |
| `observation` | 기동·대기, 새 세대 필요, 만료, 유효하지 않음, 미계측, 관측 완료를 구분한다. `OBSERVED`는 상태와 세 축, 비상정지·접촉기·모터 전압을 읽었다는 뜻이다. |
| `first_hazard` · `first_hazard_ms` | 호스트에서 처음 감지한 원인과 단조 시계 시각이다. 프로세스가 살아 있는 동안 MCU 재기동이나 발행자 교체로 지워지지 않는다. |
| `hazards` | 비상정지, 명령 수락·적용 이력, 보드 고장과 축별 고장을 누적한다. 원인이 하나라도 남으면 진단 등급은 `ERROR`다. |
| `stop` · `body_support` | `STOPPED`는 선택한 다리 세 축의 속도 관측이다. 기체 지지는 항상 `UNKNOWN`이다. |
| `motion_allowed` · `restart_allowed` | 수신 전용이므로 두 값은 항상 `false`다. |

## 3. 재현

저장소 루트에서 실행한다. Ubuntu 24.04 계열의 ROS 2 Jazzy·Fast DDS, colcon, CMake, GCC, GNU Arm Embedded 도구와 Newlib, Python 3.12의 pytest와 Unicorn 2.1.4를 사용했다.
기준 인터페이스와 GO 응답 코덱은 로컬 Git의 `44c6847207db06d232d8eee19bccab473123f815`에서 읽는다. 시작 도메인부터 연속 8개를 사용한다.

~~~bash
work=$(mktemp -d)/m43
ROS_DOMAIN_ID=61 bash tools/m43_sim/verify_sim.sh "$work"
cat "$work/summary.json"
~~~

기록 재생까지 포함하려면 새 출력 경로를 사용하고 위 검증 명령의 마지막 인수로 R7 시뮬레이션의 `bus.jsonl.gz`를 추가한다.
기록이 없으면 M34 합성 시험만 실행하며 `recorded`는 `null`이다. [검증 실행기](../../tools/m43_sim/verify_sim.sh)가 보드와 다리를 하나씩 바꿔 관측기를 기동하고 종료한다.

[패키지 생성기](../../runtime/jetson/stage.py)가 만든 `bundles/PCBA` 또는 `bundles/R7`에는 STM32용 재배치 가능 객체와 헤더, 배선표, 관측기와 ROS 메시지 라이브러리가 들어 있다.
원본 빌드의 `bundles/index.json`을 신뢰할 수 있는 곳에 별도 보관한다. SHA-256 대조는 파일의 변경·누락을 확인하며 배포자 서명을 제공하지 않는다.

~~~bash
expected=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["R7"])' "$work/bundles/index.json")
python3 -IB runtime/jetson/observe.py --bundle "$work/bundles/R7" --sha256 "$expected" --board R7 --check
~~~

`--check`는 실행 없이 묶음과 현재 CPU를 대조한다. 단독 모의 관측에는 해당 옵션 대신 `--leg FL --domain 61 --run-id 101 --record "$work/FL.csv"`를 준다.
같은 도메인·실행 ID의 가상 MCU가 없으면 대기한다. 기존 파일을 덮어쓰지 않는다.
x86_64 실행 파일을 Jetson에 복사해서 사용할 수 없다. aarch64용 관측기는 해당 아키텍처와 호환되는 Jazzy 환경에서 다시 빌드하고 검증해야 한다.

## 4. 결과

| 시험 | 확인한 결과 |
| --- | --- |
| 핀·구성 및 배포 전 검사 | 핀 시험 35건, 배포 검사 25건 통과. 보드 혼합, 파일 변경·누락, 잘못된 ELF, 중복 실행을 거부했다. |
| Cortex-M4 CPU 에뮬레이션 | 보드별 12축 정상값, 축 고장 12건과 거부 63건을 확인했다. 두 보드 모두 호스트와 관측 결과가 바이트 단위로 일치했다. |
| 수신 전용 ROS 빌드 | 프로토콜과 관측기 시험 64건 통과. 두 보드 × 네 다리에서 280프레임 중 의도한 오류 120건을 거부했다. ROS 그래프 검사 424회, 장치 방향 송신 0건이다. |
| [M34 기록 재생](../../ros_pkgs/hn_device/BENCH.md) | M42 복구 성공 기록 1,455주기의 모의 모터 응답 17,460건이 IF-12와 일치했다. ASan·UBSan 재생 일치, 재송신 0건이다. |
| 기존 경로 회귀 | M3 시험 147건과 ROS 시나리오 23개, M4 시험 114건과 ROS 시나리오 8개를 통과했다. 빌드별 중복 시험은 합산하지 않는다. |

Cortex-M4 실행 결과에서 각도·속도·토크·고장을 꺼내 독립적인 IF-12 모의 프레임으로 구성했다.
[ROS 시험](../../ros_pkgs/hn_device/test/bench_graph.py)과 [결과 대조](../../tools/m43_sim/audit.py)에서 축 순서, 부호, 포트, 최초 원인, 재연결 후 누적 위험과 CSV를 확인했다.
M34의 과거 버스 기록 재생은 별도 시험이다. 실제 CAN FD나 RS-485를 사용하지 않았다.

**판정은 수신 전용 SIM에 한정한다.** 부팅·플래시 이미지, 실물 GPIO와 DMA 설정, 전기적 차단, 실물 버스 타이밍, Jetson 실기 실행과 모터 구동은 검증 범위 밖이다.
