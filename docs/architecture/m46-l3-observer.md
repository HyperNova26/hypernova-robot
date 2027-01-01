<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M46 · L3 수신 전용 펌웨어와 Jetson ARM64 실행 환경

2027-01-01 · `SW/single-robot-patrol` · 기준 커밋 `792af6b` · 단일 기체 · 로컬 SIM

**검증 대상은 12축 모터 응답이 L3 펌웨어를 거쳐 Jetson에서 읽히는 과정이다.**
가상 MCU가 완성한 IF-12 바이트를 Linux ARM64 수신기가 직접 해석한다.
모터 명령과 물리 버스 송신은 0건이고 이동·자세 유지·자동 재출발 권한은 없다.
실물 구동은 계속 보류한다. [M45의 기동·정지 인계](./m45-safety-control.md)는 기존 PCBA·R7 SIM에서 따로 검사한다.

## 배선과 관측 가능한 값

[핀 생성기](../../firmware/hn_control/m46_pins/generate.py)는 `origin/feat/poc-pcb-v1`의 `f6414cd`에서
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

1. [Cortex-M4 이미지](../../firmware/hn_control/m46_arm/)를 전용 가상 주소에 링크하고 Unicorn에서 초기 스택과 리셋 벡터부터 실행한다.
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
   시험용 세션은 `123 / 456 / 1`이다. 세션 발급과 실제 통신 단절 감시는 검증 범위 밖이다.
6. [호스트 진단기](../../tools/m46_sim/diagnostics.py)가 별도 프로세스에서 로컬 ROS 2 Fast DDS의 `/sim/l3/diagnostics`를 구독한다.
   기본 표본은 WARN 3건과 종료 STALE 1건이다. ARM64 수신기는 ROS에 의존하지 않는다.

시간은 가상 시계로 진행한다. 20 ms마다 응답 12개를 40 µs 간격으로 배치하고 10 µs 뒤 DMA 콜백을 호출한다.
500 µs 안에 한 묶음을 완성한다. ARM64 수신기는 각 기록과 무응답 시각을 나타내는 빈 기록에서 120 ms 만료를 검사한다.
32비트 µs 시계가 넘치기 전까지만 재생한다. 이 수치들은 물리 버스 지연이나 Jetson 실시간 성능 측정값으로 사용할 수 없다.

## 로컬 재현

저장소 루트에서 실행한다. [기본 검사](./m44-handoff.md)는 호스트의 L3 수신과 구동 빌드 분리를 포함한다.
아래 전용 검사는 Ubuntu 24.04, GCC·binutils, ARM GNU Toolchain과 Newlib, Linux ARM64 교차 컴파일러와 정적 libc,
QEMU user, Python 3.12·pytest·Unicorn 2.1.4, ROS 2 Jazzy의 `rmw_fastrtps_cpp`와 `diagnostic_msgs`로 확인했다.
교차 도구 패키지는 `gcc-arm-none-eabi`, `libnewlib-arm-none-eabi`, `gcc-aarch64-linux-gnu`, `libc6-dev-arm64-cross`, `qemu-user`다.
버전이 붙은 컴파일러는 `HN_AARCH64_CC`로 선택한다.

두 커밋을 로컬에서 읽을 수 있어야 한다. 부족한 이력은 해당 원격 브랜치에서 가져온다.
기본 실행에는 캠퍼스 지도, 이전 순찰 기록, GPU와 클라우드가 필요 없다.

~~~bash
git cat-file -e 'f6414cd:hardware/ee/nucleo-carrier-lite/kicad/netlist.json' || git fetch origin feat/poc-pcb-v1
git cat-file -e '44c6847:firmware/nucleo-g474-motor-test/src/go_m8010.c' || git fetch origin main
work=$(mktemp -d)/m46
ROS_DOMAIN_ID=86 bash tools/m46_sim/verify_sim.sh "$work"
cat "$work/summary.json"
~~~

빈 출력 경로와 전용 로컬 도메인을 사용한다. [실행기](../../runtime/jetson/l3_run.py)는 패키지 안의 파일과 ELF 대상, 모드 및 해시를 확인한다.
재생할 때는 신뢰하는 빌드 결과에서 따로 보관한 `manifest_sha256`을 사용한다. 이 검사는 배포자 인증을 제공하지 않는다.

~~~bash
expected=$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["manifest_sha256"])' "$work/summary.json")
python3 -IB runtime/jetson/l3_run.py "$work/L3" --sha256 "$expected" --emulate
~~~

기존 R7 SIM의 정상 모터 응답을 길게 재생하려면 동일한 검사 명령의 두 번째 인자로 `recover/bus.jsonl.gz`, `mismatch/bus.jsonl.gz` 또는 `patrol/bus.jsonl.gz`를 준다.
출력 경로는 새로 지정한다. [대조 코드](../../tools/m46_sim/m46_capture.py)는 원래 명령을 제외하고 응답 바이트에 가상 시각을 다시 부여한다.
원본이 없으면 기본 표본만 확인하고 `summary.json`의 `recorded`가 `null`로 남는다.

## 확인 결과

| 시험 | 결과 |
| --- | --- |
| 배선과 호스트 빌드 분리 | L3 26건, 기존 보드 35건, 오프라인 4건 통과 |
| 가상 MCU | 기본 3주기에서 GO 응답 36개와 IF-12 기록 15개 대조. 오류 26종 거부. 호스트와 Cortex-M4 결과 일치 |
| Jetson용 수신기 | 호스트, ASan·UBSan, QEMU ARM64에서 동일한 84건 통과 |
| 가상 MCU 출력 교란 | 유실·중복·절단·시간 초과·세션 변경 14건 차단. 패키지 파일 6개를 각각 손상시킨 경우 모두 실행 거부 |
| M45 위치 복구 기록 재생 | 1,508주기, GO 응답 18,096개, IF-12 기록 7,540개. 원시값으로 다시 계산한 축별 관측과 일치 |
| 이번 R7 회귀 기록 3건 재생 | 정상 순찰 4,925주기, 위치 복구 1,475주기, 위치 불일치 774주기. GO 응답 86,088개와 IF-12 기록 35,870개 대조 |
| 로컬 진단 | 샘플 3건과 종료 1건을 대조했다. 종료 후 유효한 축 값, 이동 허가와 자동 재출발 허가는 모두 0건 |

이전 기록 없이 빌드한 실행 묶음과 네 가지 기록으로 각각 빌드한 실행 묶음의 파일 6개가 모두 일치했다.
별도 [통합 회귀](../../tools/verify_sim.py)에서 R7의 정상 순찰과 위치 복구는 완료됐고 위치 불일치는 보류됐다.
기존 정지 시험 15건 중 9건과 별도 고장 시험 4건에서 기체 지지 실패가 재현됐다. F15는 실패, F16은 부분 통과로 유지한다.

이 시험은 [M44에서 정한 관측 전용 범위](./m44-goal-review.md)를 다룬다.
L3에서의 실물 전원 차단, 구동 중 정지와 기체 지지, Jetson 장치 드라이버 및 실시간 성능은 판정하지 않는다.
