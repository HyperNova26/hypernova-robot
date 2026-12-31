<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HYPER v1 장치 연동과 비상정지

2026-12-30 · 설계 제안 v2 · [전체 구조](./single-robot-patrol.md) · [개발 순서와 인수 시험](./patrol-acceptance.md) · [ADR-0009](../decisions/0009-device-boundary.md)

**Jetson은 이동 허가와 장치 통신을 나눠 맡는다. STM32는 명령 수명과 모터 응답을 감시한다. 물리 비상정지는 두 컴퓨터가 멈춰도 작동해야 한다.**
아래는 팀의 6S 단일 다리 PoC 도면을 HYPER 한 대에 적용하기 위한 설계다. 배선 승인이나 실물 시험 결과를 의미하지 않는다.

## 1. 전원·통신 경로

~~~mermaid
flowchart TD
    B["6S LiPo · XT90-S · 주 퓨즈"] --> K["DC 접촉기 주접점"]
    B --> R["로직 전원 변환"]
    K --> P["PDB · 축별 퓨즈"]
    P --> J["Hip · Thigh · Calf"]
    R -->|"19 V"| H["Jetson Orin Nano"]
    R -->|"12 V"| L["ML-X120 LiDAR"]
    R -->|"5 V"| M["STM32G474RE 보드"]
    E["물리 E-stop 한 개"] -->|"NC1 · 코일 전원 차단"| K
    E -.->|"NC2 · 접점 상태"| M
    L -.->|"Gigabit Ethernet"| H
    H <-.->|"CAN FD"| M
    M <-.->|"RS-485 · 4 Mbps 목표"| J
~~~

실선은 전력과 물리 차단, 점선은 통신과 감지 경로다. 그림은 한 다리를 나타낸다.
주 전원이 유지되면 NC1 작동 후에도 로직 전원은 살아 있어 상태를 전송할 수 있다. 배터리나 주 퓨즈에서 전원이 끊기면 이 기록도 유실될 수 있다.
코일 전원과 구동 회로, 버튼 복귀 시 재투입을 막는 방식, 선택 LiDAR 전원은 EE가 실제 배선도로 확인한다. 그림의 연결선만으로 Jetson에 코일 제어 권한을 부여하지 않는다.

| 근거 | 확인한 내용 | 소프트웨어에 반영할 점 |
| --- | --- | --- |
| 단일 다리 PoC 도면 | TCAN1042, THVD1429, 한 버스의 GO-M8010-6 세 개, NC2 상태 감지 | 도면의 4 Mbps는 RS-485 목표다. CAN FD 속도와 주기는 별도로 정한다. |
| [PCBA 시제품 dd2fa2a](https://github.com/HyperNova26/hypernova-robot/blob/dd2fa2a/hardware/main-control-board/README.md#L25-L55) | TCAN3413DR, SP3485EN, BMI088, INA228, PA0 모터 전원 후단 전압, UART4는 3번 버스 | 전압 관측과 접촉기 실제 개방 피드백을 구별한다. 전류 계측만으로 잔량이 확보됐다고 판단하지 않는다. |
| [Carrier R7 f6414cd](https://github.com/HyperNova26/hypernova-robot/blob/f6414cd/hardware/ee/nucleo-carrier-next/requirements.md#L62-L84) · [Lite L3](https://github.com/HyperNova26/hypernova-robot/blob/f6414cd/hardware/ee/nucleo-carrier-lite/STATUS.md#L7-L12) | STM32 한 대, 다리별 4버스 구상. R7에서 UART4는 1번이다. L3 실물 차단 시간은 미검증이다. | 보드 판본에 따라 버스 매핑과 관측 가능한 신호가 다르다. CAN 양단 트랜시버, Jetson 핀 설정과 실제 통신을 확인한다. |
| [R7 전원·도킹안](https://github.com/HyperNova26/hypernova-robot/blob/f6414cd/hardware/ee/nucleo-carrier-next/docs/torso-power-and-docking.md#L46-L78) | 스마트 BMS, 선택적 Jetson 직접 조회, 로직 전원을 끈 유인 충전. 도킹 입력은 검증 전 미연결 | BMS를 별도 입력원으로 지원한다. 충전 중 상태를 추정하지 않는다. [큐 복구 절차](./patrol-execution.md)를 따른다. |

이 자료들은 서로 다른 설계안이다. 실제 조립한 판본의 설정 하나만 사용한다. [Jetson의 CAN 연결 조건](https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/HR/ControllerAreaNetworkCan.html)도 해당 캐리어에서 검증한다.
LiDAR 점군은 Jetson의 센서 드라이버가 받고 MCU에는 모터·보드 신호를 맡긴다.
점검·원격 조종용 카메라와 도킹 신호 등 도면에서 확인되지 않는 장치는 각 기능을 열기 전에 연결과 유효성을 검증한다.

## 2. Jetson의 장치 프로세스

`hn_device`를 C++·rclcpp 프로세스로 구성한다. 순수 변환·검사 코드는 ROS와 물리 버스 없이 시험할 수 있어야 한다.

| 구성 | 입력과 책임 | 실패 시 |
| --- | --- | --- |
| 보드 설정 | 운용 환경, 보드·펌웨어·계약 판본, 기대 축 목록, 관절 이름 ↔ 버스·모터 ID, 방향·영점·감속비, 보정 이력, 센서 출처 | 이름이나 버스 내 ID 중복, 판본 불일치, 필수값 누락 시 해당 구동을 열지 않는다. |
| 통신 어댑터 | 가상 MCU, BENCH 수신 전용, REAL SocketCAN 중 실행 환경에 맞는 경로만 연다. BMS 직접 조회는 별도 입력이다. | 재연결하면 송수신 대기열을 비우고 세대를 바꾼다. 다른 포트나 가상 신호로 전환하지 않는다. |
| 상태 변환 | 축별 위치·속도·토크·온도·오류, IMU, 전원, 충전 상태를 단위와 시각에 맞춰 제공한다. | 빠진 축과 만료된 관측을 구별한다. 새 heartbeat로 이전 측정값의 시각을 갱신하지 않는다. |
| 명령 검사와 변환 | 현재 허가에 대응하는 관절 명령만 받아 구성·한계·유효 기한과 전송 가능 여부를 검사한다. | 잘못된 묶음은 전부 거부하고 사유를 guard에 직접 알린다. 마지막 정상 목표의 유효기간을 늘리지 않는다. |

`hn_motion_guard`는 이동 허가와 상위 관절 안전 검사를 맡고, `hn_device`는 장치 설정과 독립 관측을 근거로 한 번 더 거부할 수 있다.
STM32만 모터 프로토콜을 작성한다. 관절 출력축에서 회전자 기준으로 바꾸는 방향·영점·감속비 변환은 MCU에서 한 번만 적용하는 안이다.
양쪽이 같은 보정 판본과 변환 전후 시험값을 대조한다. **SW팀이 [관절 운용 한계](./hyper-joint-limits.md)를 지정하고 판본을 관리한다.**
M3 차단 시험은 v0.1을 유지한다. [v0.2](./hyper-joint-limits-v0.2.md)는 시뮬레이션 학습 비교용이다.
실기 한계는 SW팀이 기구·전장 측정값과 구동 시험 결과를 검토해 별도로 확정한다.

### 구동 허가의 수명

| 단계 | 진입과 허용 범위 |
| --- | --- |
| 기동·재연결 | 전송 권한을 닫고 보드·축·펌웨어·계약 판본과 새 관측을 대조한다. BENCH에서는 계속 수신만 한다. |
| 점검 완료 | 비상정지 원인과 전원 상태를 확인하고 현장 재허가를 기다린다. 장치 준비와 임무 시작을 구분한다. |
| 운용 | REAL에서 현장 구동 허가, 현재 제어권, 일치하는 명령 세대와 유효한 피드백이 모두 있어야 이동 목표를 적용한다. |
| 정상 정지 | 새 이동 목표를 막고 검증된 감속·자세 안정화 절차를 수행한다. 정지에 필요한 동작과 허용 시간은 별도로 제한한다. |
| 고장·비상정지 | 정상 이동 명령과 이전 허가를 폐기한다. 물리 차단은 감속 완료를 기다리지 않는다. 복귀는 기동 점검부터 다시 진행한다. |

### 기존 ROS 계약과의 접점

- IF-07의 [DeviceFault](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_interfaces/msg/DeviceFault.msg#L7-L17)는 MCU 연결, 버튼, 축 오류와 사유를 유지한다. `estop_pressed=false` 하나로 해제 여부와 측정 유효성을 함께 표현할 수 없다.
- 별도 상태 입력 `/sw/device/power_state`를 제안한다. 버튼·접촉기·후단 전압·도킹·충전 신호 각각에 값, 출처, 원본 시각, 수신 시각과 유효성을 붙인다. 수신 시각은 수신자가 자신의 단조 시계로 기록한다. [Validity](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_interfaces/msg/Validity.msg)의 `UNAVAILABLE`, `VALID`, `STALE`, `INVALID`를 따른다.
- IF-08·23의 관절, IMU, 배터리, 진단은 [기존 토픽](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/docs/interfaces/sw-contract.md)을 활용한다. 고장과 전원 변화는 집계 주기를 기다리지 않고 guard로 보낸다. 관제 화면은 마지막 값과 관측 경과 시간을 구분한다.
- IF-20의 [JointTargets](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_interfaces/msg/JointTargets.msg)와 IF-21의 [JointCommand](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/ros_pkgs/hn_interfaces/msg/JointCommand.msg)를 후보로 유지한다. 원본 시각, 제어권 세대, 순번과 만료를 하나의 승인 명령에 묶는 확장이 필요하다. 구형 메시지에 최신 허가를 사후 결합해 REAL을 열지 않는다.

## 3. IF-12 통신 계약과 검증 범위

M2에서 [공통 프레임 정의](../../firmware/hn_link/README.md)와 [정상·오류 예제 바이트열](../../ros_pkgs/hn_device_protocol/test/test_wire.cpp)을 작성했다.
[SIM 재생 시험](../../ros_pkgs/hn_device_protocol/README.md)에서 두 보드의 명령 조립과 관측값 복원을 확인했다.
[M3 가상 장치 시험](../../ros_pkgs/hn_device/README.md)은 R7 모의 구성으로 송신과 수신을 별도 프로세스에서 수행한다.
명령만 유실되고 상태가 계속 올라오는 경우에도 미처리 명령의 적용 순번이 65 ms 동안 진행되지 않으면 차단한다.
이 한도는 로컬 시험값이며 물리 버스 지연과 차단 시간을 측정한 값이 아니다.
[M4 수신 전용 시험](../../ros_pkgs/hn_device/BENCH.md)은 PCBA·R7 중 한 구성과 한 다리를 지정해 가상 MCU의 STATUS·FB·IMU만 받는다.
발행자 교체나 단절을 감지하면 정지 확인을 폐기한다. 새 세대의 STATUS가 와도 세 축을 다시 관측할 때까지 정지 여부는 미확인이다.
[M29 가상 보드](./m29-board-sim.md)는 IF-12 명령을 메모리의 FDCAN 수신 큐에서 꺼내 네 개의 가상 반이중 UART로 전달한다.
버스 단절 중에는 새 상태를 전송할 수 없다. 관제에서는 마지막으로 받은 축 값과 실제 정지 여부를 구분해야 한다.
아래는 필수 의미다. CAN ID·부호·바이트 순서·스케일·전송 주기·지연 한도·버스 속도는 보드별 측정과 합의가 필요하다.

| 흐름 | 최소 정보 | 수신 규칙 |
| --- | --- | --- |
| 양쪽 상태와 세션 | 프로토콜 판본, 보드와 구성 식별자, 부팅 세대, 순번, heartbeat, 로컬 고장 | 어느 한쪽이 재시작하면 이전 허가와 부분 수신 명령을 폐기한다. heartbeat는 구동 명령을 갱신하지 않는다. |
| Jetson → MCU | 허가 세대, 명령 순번, 남은 유효시간, 동작 종류, 축별 목표각·각속도·토크·Kp·Kd, 묶음 식별자와 조각 번호 | 역순·중복·기한 초과·미완성·서로 다른 세대가 섞인 묶음은 거부한다. 차단 요청은 묶음 완성을 기다리지 않는다. |
| MCU → Jetson | 마지막 수락·적용 순번, 거부 사유, 축별 실제값·오류·관측 시각, 전원·버튼·IMU 상태 | 전송 성공, 명령 수락, 적용과 실제 움직임을 구분한다. 적용 응답만으로 정지를 확정하지 않는다. |

[CAN FD 데이터 한도](https://github.com/torvalds/linux/blob/master/include/uapi/linux/can.h#L88)는 프레임당 64바이트다.
12축에 32비트 값 다섯 개씩이면 목표값만 240바이트다. 분할할 경우 MCU가 같은 주기의 모든 조각을 확인한 뒤 한 묶음으로 채택한다.
한 조각이 유실돼도 일부 다리만 새 목표로 전환하지 않는다. 조각 재수신과 재조립 과정에서 원래 만료 시한을 연장하지 않는다.
양쪽 단조 시계의 절댓값을 직접 비교하지 않는다. 전송 지연 상한과 시계 오차를 포함해 원본의 남은 수명을 보장할 수 없으면 구동을 막는다.

**모드 숫자를 통과시키지 않는다.** ROS의 `MODE_CUT=2`에 대응하는 숫자 2는 [모터 프로토콜에서 엔코더 보정](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/firmware/nucleo-g474-motor-test/include/go_m8010.h#L25-L27)이다.
명령 의미별 허용 목록으로 변환한다. 정지·감쇠·자세 유지·토크 차단의 실제 구현과 적용 가능 조건을 합의하기 전까지 미정의 변환은 거부한다.
일반 운용 경로에 보정 명령을 두지 않는다.

## 4. 전원 차단과 정지 판정

| 질문 | 확인 근거 | 근거가 없거나 모순될 때 |
| --- | --- | --- |
| 비상정지가 작동했는가? | NC2 상태와 입력 회로 진단, 이전에 기록한 비상정지 원인 | 새 입력이 없으면 미확인으로 표시한다. 이미 기록한 차단 사유는 유지한다. |
| 접촉기가 실제로 열렸는가? | 검증된 접촉기 피드백 | 코일 차단 요청이나 NC2만 있으면 개방 미확인이다. |
| 모터 전압이 제거됐는가? | 후단 전압이 검증한 기준 아래로 내려간 시간과 유지 구간 | 응답 소실이나 전압 센서 부재를 0 V로 기록하지 않는다. 전압이 남으면 차단 이상을 알린다. |
| 움직임이 멎었는가? | REAL은 최신 몸체 속도와 해당 상황에 필요한 축별 관측, BENCH는 지정 축의 유효한 실측 속도 | 관측이 사라지면 정지 미확인이다. 전원 상태와 별도 표시한다. |

1. **작동** — NC1이 코일 회로를 끊는다. 감지한 MCU는 구동 허가와 미처리 명령을 폐기한다. guard는 이동을 차단하고 `hn_patrol`은 큐와 실행을 보류한다. 전원이 끊기면 능동 감쇠나 자세 유지가 불가능할 수 있으므로 기체가 주저앉을 위험을 고려한다.
2. **기록** — 버튼 감지, 차단 피드백, 전압 변화, 마지막 축 응답과 실제 정지 시각을 각각 남긴다. 이후 모터 통신이 사라져도 최초 원인을 덮어쓰지 않는다. 세부 관측이 없으면 ‘비상정지 감지 · 차단 결과 미확인’으로 표시한다.
3. **복귀** — 현장 위험 해소와 물리 해제 후 재투입 방지 상태를 확인한다. 기동 세대·보정·전원·장치 상태를 재검사하고 현장에서 명시적으로 구동을 재허가한다. 새 입력으로만 대기 상태에서 출발할 수 있다. 큐 재활성 및 임무 재개는 별도 요청이다.

## 5. 고장별 독립 대응

| 끊긴 경로 | 즉시 대응 | 복귀에 필요한 증거 |
| --- | --- | --- |
| 관제 ↔ Jetson | guard가 Auto와 Teleop 허가를 회수한다. | 새 세션과 제어권, 운영자 재개 또는 새 조종 입력 |
| 위치추정·LiDAR·보행 → guard | 필요한 입력이 무효인 모드를 차단한다. 초기 운용에서는 위치 유실 시 Teleop도 차단한다. | 최신 센서·TF·상태, 정지 및 재합류 검사 |
| guard·보행 → 장치 | 허가·관절 목표가 만료되면 새 구동을 거부한다. | 새 허가와 해당 세대의 목표 |
| Jetson ↔ STM32 | MCU가 자체 시계로 명령 만료를 감시한다. Jetson은 피드백이 끊기면 이동을 금지한다. | 양방향 통신, 새 세대와 명시적 재허가. MCU 자체 정지 감시와 상위 명령 만료를 따로 시험한다. |
| STM32 ↔ 모터 | 응답 누락·오류가 난 축을 식별하고 전체 보행을 차단한다. 통신이 끊긴 축의 정지는 미확인이다. | 축별 피드백 복구와 안전 상태 확인. 단절 시 모터 자체 동작은 실측해야 한다. |
| BMS → Jetson | 잔량을 무효 처리하고 새 임무·자동 복귀를 보류한다. 진행 중이면 안전 정지와 현장 개입을 요청한다. | 신뢰 가능한 잔량, 소비량 재계산, 운영자 확인 |

현행 [벤치 펌웨어](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/firmware/nucleo-g474-motor-test/README.md#L73-L97)는 부팅 시 정지 명령을 보내며 `read`도 모터에 FOC 명령을 전송한다.
Jetson 연결은 [후속 작업](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/firmware/nucleo-g474-motor-test/README.md#L120-L124)이다.
M4의 실물 대조에는 모터 출력을 격리하고 기동부터 CAN FD 상태를 자발적으로 보고하는 MCU 구성이 필요하다. Jetson은 수신만 한다.
축별 정보가 없으면 미확인으로 두고 해석기는 격리한 시험 입력으로 확인한다.
M6에서 [실물 시험 절차](../operations/safety.md)에 따라 별도 시험 도구로 실측한다. 시험 도구와 순찰 시스템이 동시에 모터를 제어할 수 없도록 실행 권한을 분리한다.
