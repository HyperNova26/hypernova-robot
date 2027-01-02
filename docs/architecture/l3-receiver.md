<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# L3 펌웨어와 Jetson 수신기 검증

2027-01-02 · HYPER v1 한 대 · 로컬 MOCK·SIM · [시스템 구성](./single-robot-patrol.md)

**순찰 관측에는 네 다리의 12축 응답이 모두 필요하다.** 가상 MCU가 한 주기의 응답을 모아 IF-12로 기록하고
Jetson용 Linux ARM64 수신기가 이를 해석한다. 한 다리만 확인할 때는 [별도 3축 진단](#단일-다리-3축-진단)을 사용한다.
두 수신 경로 모두 모터 명령을 만들지 않으며 이동·자세 유지·자동 재출발 권한이 없다.
실물 구동은 보류한다. [M45의 기동·정지 인계](./firmware-system-acceptance.md#기동과-제어권)는 기존 PCBA·R7 SIM에서 따로 검사한다.

## 관측과 가상 제어

2027-01-02 · `aaabf8d` 이후 보강. [L3 전용 검사](../../tools/hn_sim/l3/README.md)의 기본 빌드는 두 경로로 나뉜다.

| 프로그램 | 역할 | 확인 결과 |
| --- | --- | --- |
| 수신 전용 `0x83` | GO 응답 → 가상 Cortex-M4 → IF-12 → ARM64 수신기 | MCU 부적합 입력 28종 거부. 각 호스트 빌드에서 기록 90건, 스트림 25건 검사 |
| 제어 SIM `0x84` | ARM64 목표·허가 → IF-12 → 가상 Cortex-M4 → GO 요청·응답 → 적용 확인 | 제어·정지·무응답·전원·잘못된 입력·이전 세션 등 20개 시나리오 통과 |

[제어기](../../firmware/hn_control/boards/l3/arm/drive_sim.c)는 가상 메모리에서 기존 펌웨어를 호출한다.
[Jetson 어댑터](../../runtime/jetson/l3/sim_adapter.c)는 로컬 파이프만 사용한다.
관측 이미지와 제어 이미지의 식별자가 다르고, 두 빌드 설정을 동시에 지정하면 컴파일을 거부한다.
제어 시험 파일은 수신 전용 실행 묶음에 포함되지 않는다. 두 이미지 모두 물리 송신은 0건이다.

초기 단거리 순찰의 R7 기록 4,907주기를 두 경로에 입력했다. 각각 축 관측 58,884개와 모터 명령 58,884개를 대조했다.
명령은 원본과 바이트 단위로 일치했고, 가상 MCU의 응답과 ARM64가 확인한 적용 순번도 일치했다.
이때 관제와 MuJoCo를 연결한 주행에는 R7 모델을 사용했다. 이후 [L3 폐루프 시험](../../firmware/hn_control/test/control_trials/l3_closed_loop.py)에서는
호스트에서 실행한 가상 MCU의 직전 응답이 다음 정책 입력으로 전달되는지 별도로 확인한다.
`summary.json`에는 수신기 결과가, `drive/report.json`에는 제어기 결과와 원본 기록의 해시가 남는다.

## 배선과 관측 가능한 값

[핀 생성기](../../firmware/hn_control/boards/l3/pins/generate.py)는 `origin/feat/poc-pcb-v1`의 `f6414cd`에서
`hardware/ee/nucleo-carrier-lite/kicad/netlist.json`을 읽는다.
L3 판본, 원본 SHA-256, 송신 차단 회로, 커넥터, GPIO 40개와 [C 축 매핑](../../firmware/hn_link/src/mapping.c)을 대조한다.
변경된 회로를 자동 채택하지 않는다.

| 채널 | UART | RX | TX | DE | SIM 다리 |
| --- | --- | --- | --- | --- | --- |
| J7 | UART4 | PC11 | PC10 | PA15 | FL |
| J8 | USART1 | PC5 | PC4 | PA12 | FR |
| J9 | USART3 | PB11 | PB10 | PB14 | RL |
| J10 | UART5 | PD2 | PC12 | PB4 | RR |

J7~J10의 다리 배치는 임시로 정했다. 모터 ID 0~2, 방향, 영점, 감속비는 R7 합성 시험값이다.
`assignment_verified=false`로 기록한다. 실물 교정값으로 사용할 수 없다.

- J2 RUN 접점은 PB2와 버퍼를 거친 리셋 신호와 함께 외부 송신 차단 회로에 들어간다. MCU의 RUN 상태 표본으로 사용하지 않는다.
- 가상 부팅에서 SWD 전용 설정 후 PB2와 DE 네 개의 출력값을 모두 LOW로 먼저 기록한다. 이후 출력 모드로 바꾸고 실행 중 재설정이 없는지 검사한다.
- PA11은 극성이 검증되지 않은 비상정지 보조 입력이다. PA1 도킹 입력은 PWR 클록과 UCPD1_DBDIS 설정 뒤에 읽는다.
  두 원시 입력으로 비상정지 해제, 접촉기 상태, 모터 전압 또는 충전 완료를 추정하지 않는다.
- FDCAN2의 RX·TX·STB는 PB12·PB13·PB15다. RX 감시 설정만 모의한다. PA5의 SB6 개방 조건은 배선표에 기록하며 IMU를 구동하지 않는다.

## 실행 경로와 차단 조건

1. [Cortex-M4 이미지](../../firmware/hn_control/boards/l3/arm/)를 전용 가상 주소에 링크하고 Unicorn에서 초기 스택과 리셋 벡터부터 실행한다.
   초기화한 데이터와 0으로 지운 메모리, 가상 입출력 쓰기 순서 및 리셋 직후 이전 결과 폐기를 확인한다.
   이 ELF는 시뮬레이터용이며 보드에 플래시할 수 없다.
2. 4 Mbps 가상 UART 네 개로 16바이트 GO 응답을 받는다. 기존 DMA 수신 코드와 `44c6847`의 GO 디코더가 네 다리의 12축을 조립한다.
   핀·세션·시간·길이·CRC 오류나 축 누락·중복이 생기면 수신을 중단하고 부분 표본을 폐기한다.
3. `HN_L3_OBSERVER` 빌드만 보드 `0x83`, 구성 `0x4c330001`을 사용한다. [IF-12](../../firmware/hn_link/README.md) STATUS 1개와 FB 4개만 메모리에 기록한다.
   표본 하나는 80바이트 기록 5개다. 각 기록은 수신 시각 8바이트와 Linux CAN FD 형식 72바이트로 구성한다. 물리 장치와 SocketCAN은 열지 않는다.
4. [ARM64 수신기](../../runtime/jetson/l3/observer.c)는 외부에서 지정한 두 부팅 ID와 세대, 순번, CRC, 시각, 순서와 12축 완결성을 검사한다.
   각 축은 위치(mrad), 속도(mrad/s), 토크(mN·m), 온도(0.1 °C), 고장 코드 순이다. `valid=true`는 해당 관측만 유효하다는 뜻이다.
   안전 상태와 전압은 미확인으로 남기고 기체 지지는 `UNKNOWN`으로 표시한다.
5. 시간 초과, 고장, 세션 변경이나 입력 종료 시 이전 축 값을 지운 종료 기록을 낸다. 재접속 시 호출자가 새 세션을 지정해야 한다.
   시험용 세션은 `123 / 456 / 1`이다. 세션 발급과 물리 통신선 단절은 검증 범위 밖이다.
6. [호스트 진단기](../../tools/hn_sim/l3/diagnostics.py)가 별도 프로세스에서 로컬 ROS 2 Fast DDS의 `/sim/l3/diagnostics`를 구독한다.
   기본 표본은 WARN 3건과 종료 STALE 1건이다. ARM64 수신기는 ROS에 의존하지 않는다.

가상 DMA 콜백 시험에서는 20 ms마다 응답 12개를 40 µs 간격으로 배치하고 10 µs 뒤 콜백을 호출한다.
500 µs 안에 한 묶음을 완성한다. ARM64 수신기는 각 기록과 무응답 시각을 나타내는 빈 기록에서 120 ms 만료를 검사한다.
MCU는 1 MHz 32비트 계수기의 차이를 누적해 64비트로 확장한다. 입력은 반 주기 이내에 관측해야 한다.
약 71분 35초에 생기는 계수기 순환을 묶음 사이와 DMA 수신 도중 각각 시험했다.
IF-12 밀리초 시각의 표현 범위를 넘기면 세션을 거부한다. 정상 응답에는 MCU와 ARM64에서 각각 SIM 관절 범위와
시간 대비 이동량 검사를 적용한다. 이 시험으로 물리 버스 지연이나 Jetson 실시간 성능을 판정할 수 없다.

## L3 레지스터 수신부와 공통 처리기

[레지스터 시험](../../tools/hn_sim/l3/README.md#stm32g474re-수신부의-레지스터-시험)은
[수신 드라이버](../../firmware/hn_control/boards/l3/rx/receive.c)에서 네 UART의 원형 DMA 버퍼를 직접 읽는다.
완성된 GO 응답을 가상 DMA 콜백과 동일한 [공통 처리기](../../firmware/hn_control/bench/hn_l3_feedback.c)에 넘긴다.
시뮬레이터가 리셋 후 세션을 한 번 지정한다. CAN 감시 입력으로 세션을 설정하거나 모터 응답을 대체할 수 없다.

TIM2에서 폴링 시각을 읽고, 네 UART에서 각각 최대 한 프레임을 처리한다. 입력이 없어도 만료를 검사한다.
12축 처리기는 첫 응답의 시각을 밀리초 단위로 내림해 주기 시작을 정한다. 마지막 축을 시작 후 499 µs에 받으면
IF-12 관측을 메모리에 기록하고 500 µs에 받으면 만료된다. 부분 수신 중에는 이전 관측을 노출하지 않는다.
한 축 누락 시 비트맵은 정상 완료 `0xfff` → 대기 `0x7ff` → 만료 `0` → 다음 12축 입력 후에도 `0`이다.
수신을 재개하려면 리셋하고 세션을 다시 지정해야 한다. 수신 성공은 모터 명령 적용 확인이나 구동 허가로 쓰지 않는다.

L3 SIM 순찰 기록 4,862주기의 GO 응답 58,344개를 재생해 두 수신 경로의 IF-12 기록 24,310개가
바이트 단위로 일치함을 확인했다. 가상 시계로 재배치한 시험이므로 실제 DMA 도착 시각과 처리 여유는 측정하지 않았다.

### 단일 다리 3축 진단

[진단 이미지](../../firmware/hn_control/boards/l3/rx/leg_diagnostic.c)는 같은 UART·DMA 드라이버와
[GO 디코더 호출부](../../firmware/hn_control/bench/hn_bench_rx.c)를 사용한다. 리셋 후 FL·FR·RL·RR 중 한 포트를 지정한다.
선택한 세 관절값, 전역 축 비트맵, 순번과 보조 입력을 메모리에 남긴다. 12축 조립기와 IF-12 인코더는 링크하지 않는다.
12축 이미지에 같은 세 응답만 넣으면 나머지 축을 기다리다가 만료된다.

첫 응답부터 500 µs 안에 ID 0·1·2가 한 번씩 들어와야 한다. 연속된 묶음의 첫 응답 간격은 19.5 ms 이상 20.5 ms 미만이다.
다른 포트 입력, 중복, 누락, CRC 오류 또는 세션 변경 시 결과를 지우고 리셋까지 중단한다.
위 순찰 기록에서 [다리별로 응답을 분리해 재생](../../tools/hn_sim/l3/README.md#단일-다리-3축-수신-진단)했다.
네 다리에서 각각 4,862주기씩 읽은 관절 표본 58,344개의 위치·속도·토크·온도·고장 코드가 12축 기록과 일치했다.

## 연결을 유지한 채 수신이 멎는 경우

실행기의 `--stream HOST_BOOT MCU_BOOT GENERATION` 옵션은 표준 입력으로 연결된 로컬 파이프 또는
Unix 스트림 소켓에서 72바이트 CAN FD 형식을 읽는다. 80바이트 재생 기록 앞의 가상 시각 8바이트는 제거한다.
세션은 호출자가 지정하고 관측 결과는 한 줄에 JSON 한 건씩 즉시 출력한다. `--diagnostics`는 기존 유한 재생에만 사용한다.

- 수신기는 `CLOCK_MONOTONIC`과 `poll`을 사용한다. 시작 후 120 ms 안에 첫 12축 묶음이 완성되어야 한다.
  이후에는 직전 완성 묶음의 STATUS 첫 바이트 수신 시각에서 120 ms가 지나면 만료된다.
  다음 STATUS만 받거나 프레임 일부를 받아도 이전 관측의 기한은 늘어나지 않는다.
- MCU 시각은 묶음마다 20 ms씩 증가해야 한다. 연속 프레임을 한꺼번에 읽을 수 있지만,
  첫 STATUS 기준으로 MCU 진행보다 120 ms 이상 뒤처진 묶음은 폐기한다.
  수신 시각은 로컬 프로세스가 읽은 시각이다. 송신 전에 쌓인 대기 시간은 측정할 수 없다.
- 무응답이면 `REJECT/TIMEOUT`, 정상 입력 종료면 `END/EOF`로 끝난다. 두 경우 모두 `valid=false`이며 축 값은 없다.
  출력 파이프가 막혀 종료 기록을 쓸 수 없으면 오류 종료한다. 소비자는 종료·읽기 오류에도 마지막 관측을 폐기해야 한다.
  재접속 시 새 세션을 지정해 새 수신기를 실행한다. 이전 프로세스의 식별자 이력은 보관하지 않는다.

## 로컬 재현

저장소 루트에서 실행한다. [기본 검사](./simulation-guide.md)는 호스트의 L3 수신과 구동 빌드 분리를 포함한다.
아래 전용 검사는 Ubuntu 24.04, GCC·binutils, ARM GNU Toolchain과 Newlib, Linux ARM64 교차 컴파일러와 정적 libc,
QEMU user, Python 3.12·pytest·Unicorn 2.1.4, ROS 2 Jazzy의 `rmw_fastrtps_cpp`와 `diagnostic_msgs`로 확인했다.
교차 도구 패키지는 `gcc-arm-none-eabi`, `libnewlib-arm-none-eabi`, `gcc-aarch64-linux-gnu`, `libc6-dev-arm64-cross`, `qemu-user`다.
버전이 붙은 컴파일러는 `HN_AARCH64_CC`로 선택한다. 레지스터 수신과 단일 다리 진단까지 실행하려면
검사 전에 `HN_STM32_DRIVERS`에 로컬 STM32CubeG4의 `Drivers` 경로를 지정한다. 생략하면
`summary.json`에 `register_rx`와 `leg_diagnostic`이 없으며 두 검사는 실행되지 않은 것이다.

두 커밋을 로컬에서 읽을 수 있어야 한다. 부족한 이력은 해당 원격 브랜치에서 가져온다.
기본 실행에는 캠퍼스 지도, 이전 순찰 기록, GPU와 클라우드가 필요 없다.

~~~bash
git cat-file -e 'f6414cd:hardware/ee/nucleo-carrier-lite/kicad/netlist.json' || git fetch origin feat/poc-pcb-v1
git cat-file -e '44c6847:firmware/nucleo-g474-motor-test/src/go_m8010.c' || git fetch origin main
work=$(mktemp -d)/m46
ROS_DOMAIN_ID=86 bash tools/hn_sim/l3/verify_sim.sh "$work"
cat "$work/summary.json" "$work/drive/report.json"
~~~

빈 출력 경로와 전용 로컬 도메인을 사용한다. [실행기](../../runtime/jetson/l3_run.py)는 패키지 안의 파일과 ELF 대상, 모드 및 해시를 확인한다.
재생할 때는 신뢰하는 빌드 결과에서 따로 보관한 `manifest_sha256`을 사용한다. 이 검사는 배포자 인증을 제공하지 않는다.

~~~bash
expected=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["manifest_sha256"])' "$work/summary.json")
python3 -IB runtime/jetson/l3_run.py "$work/L3" --sha256 "$expected" --emulate
~~~

전용 검사는 위 패키지를 스트림 모드로도 실행한다. [시험 코드](../../tools/hn_sim/l3/verify.py)가 가상 MCU의 출력을
최대 25주기까지 20 ms 간격으로 공급한 뒤 송신 측을 닫지 않고 만료 기록을 기다린다.
`summary.json`의 `stream`에 비교한 축 수, 마지막 쓰기와 마지막 프레임부터 종료 관측까지의 시간, 이전 세션 거부 여부가 남는다.
기본 표본으로 아래 명령을 실행하면 완성 기록 세 건 다음에 `TIMEOUT`이 출력되고 수신기는 종료 코드 1을 반환한다.

~~~bash
python3 - "$work/L3/sample.bin" <<'PY' | python3 -IB runtime/jetson/l3_run.py "$work/L3" --sha256 "$expected" --emulate --stream 123 456 1
import pathlib, sys, time
data = pathlib.Path(sys.argv[1]).read_bytes()
for start in range(0, len(data), 400):
    sys.stdout.buffer.write(b"".join(data[i+8:i+80] for i in range(start, start+400, 80)))
    sys.stdout.buffer.flush()
    time.sleep(.02)
time.sleep(.5)
PY
~~~

기존 순찰의 정상 모터 응답을 재생하려면 검사 명령의 두 번째 인자로 `patrol/bus.jsonl.gz`를 준다.
위치 복구와 불일치 기록은 각각 `recover/bus.jsonl.gz`와 `mismatch/bus.jsonl.gz`를 사용한다.
세 번째 인자는 원본 보드에 맞춰 지정한다. 기본값은 `R7`이며 L3 순찰에는 `L3_SIM`이 필요하다.
출력 경로는 새로 지정한다. [대조 코드](../../tools/hn_sim/l3/capture.py)는 원래 명령을 제외하고 응답 바이트에 가상 시각을 다시 부여한다.
원본이 없으면 기본 표본만 확인하고 `summary.json`의 `recorded`가 `null`로 남는다.

## PCBA·R7 수신 회귀

L3와 다른 배선 판본을 사용하는 호환성 시험이다. 해당 판본의 핀과 구성 ID를 L3에 적용하지 않는다.

### 진단 해석

[진단 코드](../../ros_pkgs/hn_device/include/hn_device/bench_diagnostics.hpp)는 관측 품질과 고장 이력을 별도 필드로 기록한다.

| 필드 | 의미 |
| --- | --- |
| `observation` | 기동·대기, 새 세대 필요, 만료, 유효하지 않음, 미계측, 관측 완료를 구분한다. `OBSERVED`는 상태와 세 축, 비상정지·접촉기·모터 전압을 읽었다는 뜻이다. |
| `first_hazard` · `first_hazard_ms` | 호스트에서 처음 감지한 원인과 단조 시계 시각이다. 프로세스가 살아 있는 동안 MCU 재기동이나 발행자 교체로 지워지지 않는다. |
| `hazards` | 비상정지, 명령 수락·적용 이력, 보드 고장과 축별 고장을 누적한다. 원인이 하나라도 남으면 진단 등급은 `ERROR`다. |
| `stop` · `body_support` | `STOPPED`는 선택한 다리 세 축의 속도 관측이다. 기체 지지는 항상 `UNKNOWN`이다. |
| `motion_allowed` · `restart_allowed` | 수신 전용이므로 두 값은 항상 `false`다. |

### 기존 보드 수신 재현

저장소 루트에서 실행한다. Ubuntu 24.04 계열의 ROS 2 Jazzy·Fast DDS, colcon, CMake, GCC, GNU Arm Embedded 도구와 Newlib, Python 3.12의 pytest와 Unicorn 2.1.4를 사용했다.
기준 인터페이스와 GO 응답 코덱은 로컬 Git의 `44c6847207db06d232d8eee19bccab473123f815`에서 읽는다. 시작 도메인부터 연속 8개를 사용한다.

~~~bash
work=$(mktemp -d)/m43
ROS_DOMAIN_ID=61 bash tools/hn_sim/observer/verify_sim.sh "$work"
cat "$work/summary.json"
~~~

기록 재생까지 포함하려면 새 출력 경로를 사용하고 위 검증 명령의 마지막 인수로 R7 시뮬레이션의 `bus.jsonl.gz`를 추가한다.
기록이 없으면 M34 합성 시험만 실행하며 `recorded`는 `null`이다. [검증 실행기](../../tools/hn_sim/observer/verify_sim.sh)가 보드와 다리를 하나씩 바꿔 관측기를 기동하고 종료한다.

[패키지 생성기](../../runtime/jetson/stage.py)가 만든 `bundles/PCBA` 또는 `bundles/R7`에는 STM32용 재배치 가능 객체와 헤더, 배선표, 관측기와 ROS 메시지 라이브러리가 들어 있다.
원본 빌드의 `bundles/index.json`을 신뢰할 수 있는 곳에 별도 보관한다. SHA-256 대조는 파일의 변경·누락을 확인하며 배포자 서명을 제공하지 않는다.

~~~bash
expected=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["R7"])' "$work/bundles/index.json")
python3 -IB runtime/jetson/observe.py --bundle "$work/bundles/R7" --sha256 "$expected" --board R7 --check
~~~

`--check`는 실행 없이 묶음과 현재 CPU를 대조한다. 단독 모의 관측에는 해당 옵션 대신 `--leg FL --domain 61 --run-id 101 --record "$work/FL.csv"`를 준다.
같은 도메인·실행 ID의 가상 MCU가 없으면 대기한다. 기존 파일을 덮어쓰지 않는다.
x86_64 실행 파일을 Jetson에 복사해서 사용할 수 없다. aarch64용 관측기는 해당 아키텍처와 호환되는 Jazzy 환경에서 다시 빌드하고 검증해야 한다.
