<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# L3 관측과 제어 시뮬레이션

두 실행 경로는 [IF-12](../../../firmware/hn_link/README.md) 형식과 모델 관절 한계를 공유합니다.
서로 다른 보드·구성 ID를 사용하며 두 경로 모두 실물 장치에 접근하지 않습니다.

| 경로 | 입력과 확인하는 동작 | 출력 |
| --- | --- | --- |
| 관측기 `0x83` | 가상 DMA의 GO 응답 12개를 Cortex-M4가 수집하고 ARM64가 상태와 관절값을 검사합니다. | `L3/` 수신 전용 묶음, `summary.json` |
| 제어 시험 `0x84` | ARM64가 12축 목표를 IF-12 네 조각으로 변환하고 Cortex-M4가 기존 제어기로 가상 모터를 구동합니다. | `drive/`의 별도 에뮬레이터 파일과 `drive/report.json` |

## 실행

[기존 관측기 준비 방법](../../../docs/architecture/l3-receiver.md)에 따라 도구와 로컬 Git 객체를 준비합니다.
저장소 최상위에서 사용 중이지 않은 ROS 도메인과 새 출력 폴더를 지정합니다.

```bash
work=$(mktemp -d)/l3
ROS_DOMAIN_ID=91 bash tools/hn_sim/l3/verify_sim.sh "$work"
cat "$work/drive/report.json"
```

기존 정상 순찰의 `bus.jsonl.gz` 경로를 두 번째 인자로 주면 전체 기록도 대조합니다.
기본 입력은 R7입니다. L3 가상 보드의 기록은 세 번째 인자에 `L3_SIM`을 지정합니다.
입력에서 보드 종류를 추측하지 않으며 세션이 다르면 거절합니다.
제어 시험은 원래 관절 목표와 남은 유효 시간을 새 가상 시계로 옮겨 명령을 생성합니다.
매 주기마다 가상 MCU의 GO 명령 12개를 원본과 바이트 단위로 비교한 뒤 기록된 모터 응답을 입력하고
Jetson에서 확인한 관절 위치와 적용 순번을 대조합니다. 기록이 없으면 `recorded_rounds`는 0입니다.

## 현재 응답으로 제어하는 시험

`bash firmware/hn_control/test/verify_runtime.sh --contracts`는
[L3 폐루프 시험](../../../firmware/hn_control/test/control_trials/l3_closed_loop.py)을 포함합니다.
호스트에서 `loop_bridge_l3`로 실행하는 MCU 제어 코드가 보낸 12축 GO 명령을 MuJoCo에 적용합니다.
직전 주기의 IF-12 응답과 다음 정책의 관절 위치·속도가 일치하는지 두 정책에서 검사합니다.
첫 관측 전에는 지정된 정립 자세만 허용합니다. 보행 중 응답 한 조각이 유실되면 새 목표가
발행되지 않고 12축 제동 응답을 받는지 확인합니다. 일반 빌드와 ASan·UBSan 빌드의
버스·관절 기록도 대조합니다. 이 시험에는 과거 주행 기록을 넣지 않습니다.

## 수신 전용 어댑터

`jetson/l3-socketcan-rx`는 ARM64로 교차 컴파일만 하며 관측기 묶음에는 넣지 않습니다.
지정한 단일 인터페이스에서 STATUS와 네 개의 FB 식별자를 필터링하고 오류 프레임,
데이터그램 길이 오류, 수신 큐 손실과 시간 초과를 거부합니다. 송신·재시작 권한은 없습니다.
기존 관측기와 같은 120 ms 감시 주기를 쓰며 커널에 대기한 시간도 반영합니다.
실행 시험에서는 CAN 소켓 생성 코드가 없는 AF_UNIX 전용 빌드를 사용합니다.
호스트, ASan·UBSan, ARM64 QEMU의 검사 결과는 `jetson/rx-*.json`에 기록합니다.
실물 인터페이스 설정과 CAN 필터의 커널 동작은 이 시험 범위에 포함되지 않습니다.

## 검증 범위

- [공통 수신 처리기](../../../firmware/hn_control/bench/hn_l3_feedback.c)는 1 MHz 카운터를 64비트로 확장한 뒤
  DMA 시각과 만료를 판정합니다. 그룹 사이 및 DMA 수신 중인 시점에서 32비트 경계를 넘기는 시험을 합니다.
  카운터는 반 주기 이내에 관측해야 하며 IF-12의 32비트 밀리초 범위를 넘으면 세션을 거부합니다.
  MCU와 Jetson 양쪽에서 모델 범위와 직전 관절값 대비 이동량을 확인합니다.
- [Jetson 어댑터](../../../runtime/jetson/l3/sim_adapter.c)는 로컬 파이프 두 개로만 실행합니다.
  12축 응답과 적용 순번을 확인하기 전에는 다음 명령을 허용하지 않습니다.
  명령 또는 관측이 거부되면 우선 정지를 내보내고 해당 세션의 보행을 차단합니다.
- [제어 이미지](../../../firmware/hn_control/boards/l3/arm/drive_sim.c)는 에뮬레이터 전용 주소에서 실행됩니다.
  네 UART의 순서는 L3 배선 자료와 대조합니다. 전원과 안전 입력은 독립적인 가상 신호입니다.
  [실행 시험](./verify_drive.py)은 정상 12축 제어, 로컬 정지 인계, CAN 단절, 명령 일부 유실,
  응답 이상, 비상정지, 전원 상실과 감시 타이머 만료를 포함합니다.
- ARM64는 QEMU로 실행하며 매 응답을 ASan·UBSan 호스트 빌드와 비교합니다.
  Fast DDS는 로컬 관측 진단에만 사용합니다. 가상 모터의 제동 응답 및 로컬 자세 명령만으로
  실물 기체 지지, 실제 제어 주기, 보정값 또는 물리적 정지 성공을 판정할 수 없습니다.

## STM32G474RE 수신부의 레지스터 시험

`HN_STM32_DRIVERS`에 로컬 STM32CubeG4의 `Drivers` 폴더를 지정하면 위 검사에서
[기동·수신 코드](../../../firmware/hn_control/boards/l3/rx/receive.c)도 빌드한다.
이 디렉터리에는 CMSIS의 코어 및 STM32G4 기종 헤더와 STM32G4xx HAL의 헤더·FDCAN 소스가 필요하다.
변수를 생략하면 가상 관측기와 제어기 검사만 실행되므로 레지스터 시험 결과는 `summary.json`의
`register_rx` 필드로 구별한다. 전체 기록 대조와 수신부 단독 시험은 각각 다음과 같이 실행한다.

```bash
export HN_STM32_DRIVERS=/path/to/STM32CubeG4/Drivers
work=$(mktemp -d)/l3
ROS_DOMAIN_ID=91 bash tools/hn_sim/l3/verify_sim.sh "$work" /path/to/bus.jsonl.gz L3_SIM
# 단독 시험은 기존 관측기 시험의 arm 폴더만 필요하다.
bash firmware/hn_control/boards/l3/rx/verify.sh "$work/arm" "$work/rx-only"
```

- [STM32G474RE 핀 대체 기능 표](https://www.st.com/resource/en/datasheet/stm32g474re.pdf)와
  L3 핀 목록에 맞춰 PC11·PC5·PB11·PD2를 UART4·USART1·USART3·UART5의 수신으로 선택한다.
  PB2와 네 DE의 출력을 낮게 미리 설정하고, UART 송신과 CAN 송신 핀은 설정하지 않는다.
  PB12의 FDCAN2는 버스 관측 모드만 사용하며 외부 CAN 트랜시버의 대기 상태는 바꾸지 않는다.
- 테스트 설정은 HSI16 기반 64 MHz, UART 4 Mbit/s, 가상 CAN FD 중재 500 kbit/s 및 데이터 2 Mbit/s다.
  수신 순서는 원형 DMA와 FIFO0로 확인한다. [에뮬레이터](../../../firmware/hn_control/boards/l3/rx/emulate.py)가
  준비 플래그, TIM2 시각, 세션 식별자와 원시 바이트를 제공한다. Cortex-M4는 DMA 잔량으로
  패킷을 조립하고 [기존 관측기](../../../firmware/hn_control/boards/l3/arm/observer.c)와 같은
  `hn_l3_feedback_step`으로 세션, CRC, 관절값, 축 중복 및 만료를 검사한다.
- 20 ms 주기마다 네 UART에 각 3개씩 응답을 넣는다. 드라이버는 폴링할 때 UART별로 최대 한 프레임을 읽고
  빈 버퍼를 마지막으로 본 시각으로 미처리 바이트의 최대 나이를 제한한다. 데이터가 없어도 시간 검사를 진행한다.
  500 µs 안에 12축이 모인 폴링에서만 STATUS 1개와 FB 4개를 메모리에 남긴다.
  부분 수신 중에는 이전 기록이 비어 있고, 누락 만료·CRC 오류·DMA 손실 시 리셋까지 수신을 중단한다.
  `rx/report.json`의 `mask_trace`는 정상 완료, 일부 응답, 만료, 다음 정상 입력 순서의 축 비트맵이다.
- `rx/if12.bin`을 `arm/if12.bin`과 비교한다. 순찰 기록도 지정했다면 `rx/recorded.canfd`를
  `recorded.canfd`와 바이트 단위로 비교한 뒤 레지스터 경로의 결과를 호스트, ASan·UBSan, ARM64 QEMU에서 읽는다.
  시험이 끝날 때까지 물리 송신은 없으며 CAN 감시 입력 자체는 12축 응답을 채울 수 없다.
- 이 실행물은 순찰용 제어 이미지와 분리된다. 물리 신호나 처리 여유, 실제 전원 차단을 입증하지 않는다.
  [SocketCAN](https://docs.kernel.org/networking/can.html) 수신 대상도 별도 빌드하며 시험에서는
  로컬 데이터그램을 사용한다. 두 실행물을 관측기 배포 묶음에 넣지 않는다.

### 단일 다리 3축 수신 진단

`HN_STM32_DRIVERS`를 지정하면 [3축 진단용 이미지](../../../firmware/hn_control/boards/l3/rx/leg_diagnostic.c)도
별도로 빌드한다. 이 이미지는 동일한 UART·원형 DMA 수신 코드와 `hn_bench_dma`를 사용한다.
선택한 다리의 3개 응답만 메모리에 보관한다. 12축 조립기, IF-12 인코더 및 모터 송신기는
링크하지 않는다. 기존 12축 관측기에 3축만 제공하면 미완료로 남고 기한이 지나면 세션이 종료된다.

| 선택 | 가상 수신 포트 | 전역 축 번호 | 완료 마스크 |
| --- | --- | --- | --- |
| FL | UART4 | 0–2 | `0x007` |
| FR | USART1 | 3–5 | `0x038` |
| RL | USART3 | 6–8 | `0x1c0` |
| RR | UART5 | 9–11 | `0xe00` |

[시험 코드](../../../firmware/hn_control/boards/l3/rx/emulate_leg.py)는 리셋마다 대상 다리를 지정한다.
첫 응답부터 500 µs 안에 서로 다른 ID 0·1·2가 모두 들어와야 한다. 다음 묶음의 첫 응답은
직전 묶음 시작 후 19.5 ms 이상 20.5 ms 미만에 받는다. 첫 묶음에도 세션 시작부터 20.5 ms의
무응답 제한을 적용한다. 이 시간은 시뮬레이션 입력 조건이다. 다른 포트 입력, 다리·세션 변경,
CRC 오류, 중복, 누락 또는 무응답으로 실패하면 기록을 지우고 리셋까지 중단한다.
`rx/leg.json`과 `summary.json`의 `leg_diagnostic`에서 결과를 볼 수 있다.
`rx/leg-samples.bin`에는 다리별로 3회씩 수신한 관절값이 들어 있다.

한 다리의 가상 GO 응답을 직접 재생할 수도 있다. 아래 예시는 기존 시험 데이터에서
FL만 추출한다. 한 묶음은 16바이트 응답 3개이며 시간은 20 ms 간격으로 합성한다.

```bash
python3 - "$work" <<'PY'
from pathlib import Path
import sys
work = Path(sys.argv[1])
data = (work/"arm/go.bin").read_bytes()
(work/"fl.go").write_bytes(b"".join(data[p:p+48] for p in range(0, len(data), 192)))
PY
python3 -B firmware/hn_control/boards/l3/rx/emulate_leg.py --replay "$work/rx" FL "$work/fl.go" "$work/fl.jsonl"
```

각 줄에는 실제로 입력된 3축의 슬롯·각도·속도·토크·온도·고장 코드가 기록된다.
상태값은 모델 보정값 기준이다. 실물 모터의 응답 여부나 제동·기체 지지 상태를 판정하지 않는다.
