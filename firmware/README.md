# Firmware

MCU, 모터 컨트롤러, 센서 인터페이스처럼 보드에 올라가는 저수준 소프트웨어를 둡니다.

## M46 L3 수신 전용 펌웨어

[L3 핀 생성기](./hn_control/m46_pins/)와 [Cortex-M4 부팅 이미지](./hn_control/m46_arm/)는 가상 장치 전용입니다.
[통합 검사](../docs/architecture/m46-l3-observer.md)에서 GO 모터 응답을 넣고 IF-12 기록을 Jetson용 ARM64 수신기로 재생합니다.
실물 플래시와 모터 송신 경로는 포함하지 않습니다.

## M45 가상 보드 안전 제어

[기동과 정지 인계](../docs/architecture/m45-safety-control.md)는 전원과 안전 입력이 모두 확인된 보드에서만 출력을 허용합니다.
기존 긴급 차단 프레임은 유지하며, 별도 가상 IF-12 인계 프레임을 검증한 MCU가 자세 제어 가능 여부를 판정합니다.
`bash firmware/hn_control/test/verify_runtime.sh --contracts --arm`으로 PCBA·R7 회귀와 Cortex-M4 에뮬레이션을 실행합니다.

## M43 보드별 수신 객체

[배선표](./hn_control/m43_pins/)를 C 매핑과 대조하고 [Cortex-M4 수신 객체](./hn_control/m43_arm/)를 PCBA와 R7에 각각 생성합니다.
[검증 절차](../docs/architecture/m43-device-readiness.md)에 따라 CPU 에뮬레이터의 관측을 ROS 진단과 대조합니다.
출력물은 재배치 가능한 객체입니다. 실물 부팅·플래시와 모터 송신은 지원하지 않습니다.

## M34 수신 전용 시험

[STM32 UART DMA 수신부](./hn_control/m34_bench/hn_bench_rx.c)는 가상 캡처만 처리합니다.
[수신 전용 절차](../ros_pkgs/hn_device/BENCH.md)에서 PCBA와 R7 설정, 관측 만료와 송신 0건을 대조합니다.
Cortex-M4 객체는 보드에 올릴 수 있는 이미지가 아닙니다. [M34 인수 결과](../docs/architecture/m34-hardware-readiness.md)에 고장 시 지지 실패와 남은 실물 시험을 정리했습니다.

## 시뮬레이션 통신 계약

[hn_link](./hn_link/README.md)는 M2에서 Jetson과 STM32가 공유하는 IF-12 프레임과 모의 수신기를 정의합니다.
실기 통신과 플래시 기능은 없으며 [검증 스크립트](../ros_pkgs/hn_device_protocol/test/verify_sim.sh)에서 PC 실행과 Cortex-M4 컴파일을 확인합니다.

[hn_control의 C11 검사기](./hn_control/src/hn_sim_guard.c)는 M3 가상 MCU가 수락할 12축 목표를 검증합니다.
[생성기](../tools/generate_hn_sim_limits.py)가 M18에서 고정한 SIM v0.1을 읽어 빌드 디렉터리에 정수 한계표를 만듭니다.
실물용 보정값과 보드 드라이버는 포함하지 않습니다. [펌웨어와 시스템 SW의 완료 기준](../docs/architecture/firmware-system-acceptance.md)에서 통합 순서와 남은 시험을 확인할 수 있습니다.

[M22 가상 4버스](../docs/architecture/m22-motor-bus.md)는 [C11 제어 코어](./hn_control/include/hn_control.h)와 독립 가상 모터를 연결합니다.
저장소 루트에서 `bash firmware/hn_control/test/verify_sim.sh --physics`로 PCBA와 R7의 모터 송수신과 고장 차단을 재현합니다.
기준판의 GO 코덱과 벡터를 임시 경로에만 추출합니다. 보드 이미지, UART 드라이버와 모터 구동 기능은 포함하지 않습니다.

[M23 펌웨어와 MuJoCo 폐루프](../docs/architecture/m23-closed-loop.md)는 가상 모터에 전달된 목표로만 토크를 계산하고 호스트가 받은 관절값으로 다음 목표를 정합니다.
`bash firmware/hn_control/test/verify_loop.sh`로 실행합니다. 정상 감속은 자세를 유지했으나 고장 차단 후에는 몸통이 지면에 닿았습니다. 실물 운용은 미승인입니다.

[M23.1 안전 정지](../docs/architecture/m23-1-safe-stop.md)는 정상 감속과 긴급 차단을 분리하고 [C11 감시기](./hn_control/include/hn_stop_monitor.h)로 물리 관측과 재출발 자격을 검사합니다.
`bash firmware/hn_control/test/verify_stop.sh`로 모의 전원 상실과 감속 중 고장을 재현합니다. 별도 수동 지지 장치는 시뮬레이션 가정입니다.

[M27.1 고장 시 지지](../docs/architecture/m27-1-fault-support.md)는 캠퍼스에서 모터 오류와 전원 차단을 비교합니다.
모터 송신 시 보드·설정·호스트와 MCU의 부팅 ID·세대를 로컬 티켓에 고정합니다. 이전 부팅의 콜백은 현재 구동이나 제동 응답에 포함하지 않습니다.
감시기가 지지를 확인한 뒤 다시 움직이면 이번 관측으로는 재출발할 수 없습니다. GO와 IF-12의 통신 형식은 유지합니다.

[M28 MCU 런타임](../docs/architecture/m28-mcu-runtime.md)은 [C11 이벤트 처리](./hn_control/include/hn_runtime.h)와 [버스별 수신](./hn_control/include/hn_serial.h)을 물리 시험에 연결합니다.
저장소 루트에서 `bash firmware/hn_control/test/verify_runtime.sh --arm`으로 두 보드 설정, 제어 루프 정지와 Cortex-M4 CPU 에뮬레이션을 검증합니다.
`--arm`을 생략하면 PC와 MuJoCo 시험을 실행합니다. STM32 주변장치와 실제 워치독은 검증하지 않았습니다.

[M29 가상 보드](../docs/architecture/m29-board-sim.md)는 [보드 이벤트 처리](./hn_control/include/hn_board.h), [FDCAN](./hn_control/include/hn_fdcan.h)과 [UART](./hn_control/include/hn_uart.h)를 연결합니다.
저장소 루트에서 `bash firmware/hn_control/test/verify_runtime.sh --board --arm`으로 M28 회귀 시험과 보행 중 CAN 단절·수신 DMA 오류를 검사합니다.
주변장치는 메모리에서 모의합니다. 실물 장치에 접속하거나 플래시 이미지를 생성하지 않습니다.

[M30 고장 유형별 안전 정지](../docs/architecture/m30-fault-stop.md)는 [모의 MCU 전용 자세 제어](./hn_control/src/hn_support.c)와 기존 제동·독립 차단 경로를 구분합니다.
저장소 루트에서 `bash firmware/hn_control/test/verify_runtime.sh --fault-stop --arm`을 실행합니다.
실물 전원 감지와 지지 장치는 미검증입니다. 모의 정지 후 재출발은 허용하지 않습니다.

[M31 부분 고장 대응](../docs/architecture/m31-partial-stop.md)은 축·다리별 제동 결과와 경사·요철의 정지 안정성을 대조합니다.
저장소 루트에서 `bash firmware/hn_control/test/verify_runtime.sh --partial --arm`을 실행합니다.
기본 기체는 부분 고장 시 제동 후에도 지지를 잃었습니다. 독립 지지 요청은 시뮬레이션에만 사용합니다.

[M32 전체 시스템 통합](../docs/architecture/m32-system-integration.md)은 같은 R7 가상 보드에서 관제부터 12축 모의 피드백까지 대조합니다.
`bash ros_pkgs/hn_patrol/test/verify_sim.sh --m32`로 실행합니다. STM32에 이미지를 쓰거나 모터를 연결하는 단계는 없습니다.

[M33 순찰 운용](../docs/architecture/m33-patrol-operations.md)에서는 SIM 전용 6방향 보행을 사용합니다.
같은 수동 제어 세대에서 방향을 바꾸거나 다른 축을 함께 명령할 수 없습니다. 정지와 지지 확인 후 새 허가가 필요합니다.
`bash ros_pkgs/hn_patrol/test/verify_sim.sh --m33`이 가상 보드의 원본 실행과 ASan·UBSan 재생을 대조합니다.

## HYPER v1 실행 계약

[M38 전용 계약](../docs/architecture/m38-hyper-contracts.md)은 보드 배선, IF-12 피드백, 보행 정책과 전원 감시의 변경 범위를 구분합니다.
[M39 코드 구조](../docs/architecture/m39-layer-separation.md)에서 펌웨어와 호스트는 [보드 매핑](./hn_link/src/mapping.c)을 함께 읽습니다.
호스트의 피드백 해석과 보행 제어는 [hn_runtime](../runtime/hn_runtime/)에 있습니다.
`bash firmware/hn_control/test/verify_runtime.sh --contracts`로 M37 15건과 배선 대조, 정책 교체, 전원·제동 고장 시험을 실행합니다.
[M40 방향 반전 시험](../docs/architecture/m40-patrol-stability.md)도 함께 실행해 고장 정지 관측과 재출발 차단을 대조합니다.
[M41 통합 평가](../docs/architecture/m41-final-acceptance.md)에서 이 결과를 12축 순찰과 수신 전용 재생 결과에 연결합니다. 실물 구동은 미승인입니다.
`--arm`은 Cortex-M4 CPU 에뮬레이션을 추가합니다. 실제 보드와 모터는 사용하지 않습니다.

## 보드별 기록

target마다 가능하면 이만큼은 남깁니다.

- 지원 보드와 하드웨어 revision
- toolchain과 버전
- build, flash, 복구 절차
- pinout, bus ID, 통신 protocol과 timing
- bench test 결과
- watchdog, safe state, fault code

빌드된 binary와 개인 IDE 설정은 커밋하지 않습니다. release에 binary가 필요하면 source commit, toolchain, checksum, 지원 보드 revision을 같이 배포합니다.
