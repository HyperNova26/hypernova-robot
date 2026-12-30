# HyperNova SW 아키텍처 이해하기

- 문서 상태: **초안**
- 초안 작성: 2026-08-23 · 순찰 설계 v2 반영: 2026-12-30
- 대상: HyperNova SW팀과 SW 인터페이스를 함께 정해야 하는 팀원

[한 대 순찰 설계 v2](./single-robot-patrol.md) · [장치 연동 상세](./device-integration.md) · [구현 순서와 인수 조건](./patrol-acceptance.md)

**현행** [원격 main 44c6847의 시뮬레이터](https://github.com/HyperNova26/hypernova-robot/blob/44c6847/policies/route_walk/sim_nav.py#L88-L186)는
보행 입력으로 `/cmd_vel`을 받는다. 보행과 위치추정 상태는 각각 `LocomotionStatus`, `LocalizationStatus`로 전달한다.

**설계 제안** 아래에서는 HYPER v1 한 대를 대상으로 정상·고장 상황에서 명령과 상태가
어떻게 흐를지 설명한다. 네 프로세스와 장치 보호 절차는 구현·검증할 내용이다.
Motion Intent, Joint Target 등은 흐름을 설명하기 위한 개념명이다.

## 1. 먼저 한 문장으로 이해하기

> **SW는 운영자가 승인한 순찰과 수동조작 중 어느 쪽에 이동을 허용할지 결정하고,
> AICV가 만든 관절 목표를 검사해 장치에 전달하며, 상태와 고장을 운영자에게 알린다.**

시스템 SW는 센서마다 다른 데이터를 공통 형식으로 바꾸고,
Teleop과 Autonomous 중 누가 명령할 수 있는지 결정하고, AICV가 만든 관절 목표가
실기에서 실행 가능한지 검사한다. Jetson 쪽 통신이 끊어져도 MCU가 로컬에서 멈출
수 있도록 만드는 것도 SW의 책임이다.

실제 구동까지 네 단계로 확인한다.

1. **Command Authority**가 Teleop과 Autonomous 중 현재 허용된 출처 하나를 선택한다.
2. **Software Safety Gateway**가 관절 목표를 현재 허가와 운용 한계에 대조한다.
3. **Device Integration**이 허가와 장치 상태, 보드별 매핑을 다시 확인하고 명령을 변환한다.
4. **Embedded Control**이 MCU에서 명령 수명과 모터 응답을 감시한다.

Operator나 AICV가 MCU를 직접 제어하는 경로는 두지 않는다.

## 2. SW가 시스템에서 연결하는 것

~~~mermaid
flowchart LR
    OP["운영자"]
    AI["AICV<br/>인지 · Navigation · Locomotion"]
    HW["전자 장치<br/>센서 · MCU · Motor Driver"]

    subgraph SW["SW — Middleware, Control & Integration"]
        OI["Operator Interface<br/>임무 · Teleop · 상태 확인"]
        MP["hn_patrol<br/>임무 큐 · 승인 경로 · 점검"]
        CA["Command Authority<br/>모드 · 명령 출처 선택 · 속도 검사"]
        SG["Software Safety Gateway<br/>관절 명령 검증 · 제한"]
        DI["Device Integration<br/>장치별 명령 검증 · 데이터 변환"]
        EC["Embedded Control<br/>MCU 관절 · 모터 제어"]
        PR["Platform Runtime<br/>인터페이스 · 실행 · 설정 · 진단"]
    end

    OP -->|"Mission · Teleop"| OI
    OI -->|"Teleop Motion Intent"| CA
    OI <-->|"임무 요청 · 진행 상태"| MP
    MP <-->|"승인 구간 · 추종 결과"| AI
    MP -->|"실행 허가 요청"| CA
    AI -->|"Nav2 후보 /cmd_vel_nav"| CA
    CA -->|"보행 입력 /cmd_vel"| AI
    AI -->|"Joint Target"| SG
    SG -->|"Safe Joint Command"| DI
    DI <-->|"Command · State · Fault"| EC
    EC <-->|"Motor command · feedback"| HW
    HW -->|"Raw sensor data"| DI
    DI -->|"Standard sensor data · Joint state"| AI
    DI -->|"Joint state · Hardware status"| SG
    SG -->|"Safety status · Fault"| CA
    SG -->|"Safety status · Fault"| OI

    PR -.->|"interfaces · config · lifecycle"| OI
    PR -.->|"interfaces · config · lifecycle"| CA
    PR -.->|"interfaces · config · lifecycle"| SG
    PR -.->|"interfaces · config · lifecycle"| DI
    PR -.->|"version · config"| EC
~~~

Platform Runtime의 점선은 주 명령 흐름이 아니다. 공통 데이터 형식과 설정을
제공하고 각 기능을 실행·감시한다는 지원 관계다.

## 3. 기능별 책임과 네 프로세스

그림의 기능을 Jetson에서 실행할 시스템 SW 프로세스 네 개에 다음과 같이 배치한다.

| 프로세스 | 맡는 일 |
| --- | --- |
| `hn_gateway` | Operator Interface에서 운영자 세션과 요청을 확인하고 상태를 전달한다. |
| `hn_patrol` | Mission Control을 맡아 하나의 큐에서 승인 경로를 실행하고 점검 결과를 관리한다. |
| `hn_motion_guard` | Command Authority에서 이동 허가와 속도 후보를 검사하고 최종 `/cmd_vel`을 단독 발행한다. 실기에서는 Software Safety Gateway에서 관절 목표에도 현재 허가와 관절 한계를 적용한다. |
| `hn_device` | Device Integration에서 관절 명령의 허가·시각·한계, 보드·축 매핑, 단위와 모드를 다시 검사한다. Jetson에서 MCU에 구동 요청을 보내는 유일한 프로세스다. |

Platform Runtime은 공통 실행 환경이고 Embedded Control은 MCU에서 동작한다.
아래 실기 흐름은 `REAL`의 12축을 대상으로 한다. 충전은 인계점에서 현장 담당자가 수동으로 하고 재기동 후에도 큐를 보류한다.
`MOCK`은 모의 입력, `SIM`은 시뮬레이터를 사용한다. 새로 제안하는 `BENCH`는 한 다리의 3축과 전원·고장 상태만 읽고 구동 명령과 주행을 금지한다.

### 3.1 Operator Interface — 사람과 시스템의 경계

운영자의 입력을 시스템 명령으로 바꾸고, 시스템 상태를 사람이 이해할 수 있게
보여 준다.

포함 기능:

- **임무 관리 화면**은 생성·취소 요청을 전달하고 진행 상태를 표시한다.
- **Teleoperation**: 조이스틱이나 키보드 입력을 이동 요청으로 변환
- **Status & Alarm**: 모드, 임무, 장치, 안전과 고장 상태 표시

| 방향 | 데이터 | 쉬운 의미 |
| --- | --- | --- |
| 운영자 → 시스템 | Mission Request | “이 waypoint들을 순찰해 줘” |
| 운영자 → 시스템 | Mode Request | “Teleop 모드로 바꿔 줘” |
| 운영자 → 시스템 | Teleop Motion Intent | “이 방향과 속도로 움직여 줘” |
| 시스템 → 운영자 | Mission State | 임무 진행·완료·실패 상태 |
| 시스템 → 운영자 | Robot Mode | IDLE·AUTO·TELEOP·PAUSED·ESTOP·ERROR 상태 |
| 시스템 → 운영자 | Safety Status / Fault | 무엇이 차단되었고 왜 멈췄는지 |

수동조작도 Motion Intent로 만들고 Autonomous와 동일한 안전 경로를 사용한다.
Operator Interface가 직접 관절 목표나 MCU 명령을 만들면 안전 경계를 우회하기
때문이다.

### 3.2 Platform Runtime — 공통 실행 환경

로봇 행동을 직접 결정하지는 않는다. 대신 모든 SW가 같은 인터페이스와 설정으로
실행되고, 문제가 생겼을 때 원인을 찾을 수 있게 만든다.

포함 기능:

- **ROS 2 Interfaces**: 팀 사이의 공통 message·service·action 계약
- **Bringup & Lifecycle**: 시작·종료 순서와 준비·활성·고장 상태 관리
- **Runtime Configuration**: URDF, calibration, limit, timeout, Time·TF 설정
- **Monitoring & Recording**: diagnostics, event log, rosbag 기록

이 블록은 “각자 컴퓨터에서는 되는데 통합하면 안 되는 상황”을 줄이기 위해
필요하다. 실행 기록에는 SW commit, MCU firmware, 기체·전자 revision,
configuration과 calibration version을 함께 남긴다.

### 3.3 Device Integration — 장치 입출력과 변환

센서와 MCU는 제조사 SDK, raw packet, CAN/UART frame 등 서로 다른 형태로 데이터를
주고받는다. Device Integration은 이 차이를 상위 시스템에서 숨긴다.

포함 기능:

- **Sensor Integration**: LiDAR·Camera·IMU SDK와 driver, 표준 센서 데이터 변환
- **Actuator Bridge**: Jetson–MCU 명령 전송과 상태 수신
- **Hardware State Adapter**: 관절·장치 상태와 fault를 공통 상태로 변환

| 장치 쪽 데이터 | SW 공통 데이터 |
| --- | --- |
| LiDAR vendor packet | Point cloud와 sensor status |
| Camera stream | Image와 camera calibration |
| IMU frame | Angular velocity·acceleration·orientation |
| MCU telemetry | Joint state·current·temperature·fault |
| SW actuator command | MCU command frame |

장치 SDK를 AICV가 직접 사용하면 센서 교체가 AICV 전체의 변경으로 번진다. Device
Integration에서 표준화하면 AICV는 센서 모델보다 데이터 의미에 집중할 수 있고,
실기와 시뮬레이션도 가능한 한 같은 상위 인터페이스를 사용할 수 있다.

### 3.4 Command Authority — 누가 명령할 수 있는지 결정

현재 상황에서 어떤 명령 출처가 권한을 가지는지 결정하고 몸체 속도를 검사한다.
관절별 목표 검사는 보행 정책이 값을 계산한 다음 단계에서 한다.

포함 기능:

- **Mode Management**: 이동 모드와 정지·고장 상태 관리
- **Command Arbitration**: Teleop과 Autonomous 중 허용된 입력 선택
- **Command Validity Monitoring**: heartbeat·timestamp·timeout 확인

입력은 Teleop Motion Intent와 Autonomous Motion Intent이고, 출력은 하나의
Authorized Motion Intent다. Teleop 모드에서는 Navigation이 계속 계산하더라도
그 명령은 actuator 경로로 선택되지 않는다.

명령 우선순위를 한곳에 모아야 “지금 누가 로봇을 조종하고 있는가?”에 한 가지
답을 줄 수 있다.

### 3.5 Software Safety Gateway — 명령 내용이 실행 가능한지 검사

AICV Locomotion Policy가 만든 Joint Target이 형식상 올바르고 현재 상태에서 실행
가능한지 확인한다. 통과한 결과만 Safe Joint Command로 Device Integration에 보낸다.

**SW팀이 [관절 운용 한계](./hyper-joint-limits.md)를 지정하고 변경을 승인한다.**
기구·전장 담당자는 물리 제약과 측정 근거를 제공하고, AICV는 지정한 판본에 맞춰 보행 정책을 검증한다.

포함 기능:

- **Command Validation**: joint 구성, timestamp, 유효기간과 비정상 값 검사
- **Safety Limits & Fallback**: 위치·속도·토크·변화율 제한과 대체 안전 동작
- **Fault Management**: 고장 판정, 명령 차단과 상태 보고

여기서 Safe는 “절대 사고가 나지 않는다”는 뜻이 아니다. 승인된 인터페이스와
제한을 통과했다는 뜻이다. 물리 E-stop과 전원 차단은 별도의 하드웨어 안전
경로이며 Software Safety Gateway가 이를 대체하지 않는다.

고장을 발견하면 Operator와 Command Authority에 알려 새로운 명령이 선택되지 않게 한다.

### 3.6 Embedded Control — 마지막 실시간 실행 계층

MCU에서 실행되는 SW다. Jetson에서 받은 안전 명령을 실제 motor 통신과 관절 제어로
바꾸고 결과를 다시 Jetson으로 보낸다.

포함 기능:

- **Command & Calibration**: 명령 수신, 관절 방향·offset·비율 보정
- **Joint Control**: 낮은 주기의 목표를 제어 주기에 맞게 보간하고 관절 제어
- **Motor Interface & Local Safety**: motor protocol, feedback, local watchdog과 fault

Embedded Control을 별도로 둔 가장 큰 이유는 마지막 안전 판단을 Jetson에만
의존하지 않기 위해서다. ROS 2가 멈추거나 케이블이 빠져 새 명령이 오지 않으면
MCU는 자체 시계로 명령을 만료시키고 검증된 안전 동작으로 전환해야 한다.

### 3.7 Mission Control — 임무 순서와 진행 기록

`hn_patrol`은 예약 시각이 된 작업을 하나씩 선택한다. 실제 출발 전에는 승인 경로와 에너지를 확인하고 이동 허가를 요청한다.
충전이 필요하면 원래 임무와 연결된 충전 작업을 하나만 넣는다. 운영자가 개입하거나 안전 문제가 발생하면
마지막으로 확인한 지점과 미점검 목록을 보존한다. [충전과 재개 규칙](./patrol-execution.md)은 실행 환경에 따라 다르다.

## 4. 데이터 이름을 헷갈리지 않는 방법

| 데이터 | 답하는 질문 | 예시 내용 |
| --- | --- | --- |
| Motion Intent | 몸체를 어떻게 움직이고 싶은가? | 전진·횡이동 속도, 회전 속도 |
| Authorized Motion Intent | 지금 권한을 가진 이동 요청은 무엇인가? | Teleop 또는 Autonomous 중 선택된 하나 |
| Joint Target | 그 움직임을 만들려면 관절이 어떻게 움직여야 하는가? | 관절별 position·velocity·torque 목표 |
| Safe Joint Command | 현재 상태에서 실제로 보내도 되는가? | 검증·제한 적용을 마친 관절 명령 |
| Joint State | 관절이 실제로 어떻게 움직이고 있는가? | 실제 위치·속도·effort |
| Hardware Status | 장치가 정상인가? | 전류·온도·통신·driver fault |
| Robot State | 로봇 몸체 전체가 어떤 상태인가? | 자세·속도·접촉·관절 상태를 융합한 결과 |

Device Integration은 관절과 센서 관측을 제공한다. AICV는 이를 융합해 몸체 운동과 위치를 추정한다.
`hn_motion_guard`는 추정값과 장치 상태를 대조해 이동 가능 여부를 판단하고 관제용 통합 상태를 발행한다.

## 5. 시나리오로 따라가는 시스템 흐름

### 5.1 정상적인 자율 임무

~~~mermaid
sequenceDiagram
    actor Operator as 운영자
    participant OI as Operator Interface
    participant MP as hn_patrol
    participant PS as AICV Perception & State Estimation
    participant NAV as AICV Navigation
    participant CA as Command Authority
    participant LP as AICV Locomotion Policy
    participant SG as Software Safety Gateway
    participant DI as Device Integration
    participant MCU as Embedded Control

    Operator->>OI: 승인된 임무 시작 요청
    OI->>MP: Mission Request
    MP->>NAV: 승인 구간 추종 요청
    MP->>CA: 해당 구간 실행 허가 요청
    NAV->>CA: 속도 후보 /cmd_vel_nav
    CA->>CA: AUTO 허가와 명령 유효성 확인
    CA->>LP: 최종 속도 /cmd_vel
    LP->>SG: Joint Target
    SG->>SG: 형식·관절 제한·현재 상태 검사
    SG->>DI: Safe Joint Command
    DI->>MCU: Actuator Command
    MCU-->>DI: Joint State · Hardware Status
    DI-->>SG: Joint State · Hardware Status
    DI-->>PS: 표준 센서 데이터 · Joint State
    PS-->>NAV: Robot State · Environment
    NAV-->>MP: 구간 추종 결과
    MP-->>OI: Mission State
    OI-->>Operator: 진행 상태 표시
~~~

Navigation과 Locomotion Policy의 출력은 MCU로 바로 가지 않는다. 명령 권한과 안전
검증은 알고리즘 성능과 별개로 유지한다.

### 5.2 Teleop으로 전환

~~~mermaid
sequenceDiagram
    actor Operator as 운영자
    participant OI as Operator Interface
    participant CA as Command Authority
    participant LP as AICV Locomotion Policy
    participant SG as Software Safety Gateway
    participant DI as Device Integration
    participant MCU as Embedded Control

    Operator->>OI: Teleop 모드 요청
    OI->>CA: Mode Request = TELEOP
    CA->>CA: 기존 이동 허가 회수 및 실측 정지 확인
    CA-->>OI: Robot Mode = TELEOP
    loop 조이스틱을 누르는 동안
        Operator->>OI: 조이스틱 입력
        OI->>CA: Teleop Motion Intent + heartbeat
        CA->>CA: Teleop 출처 선택
        CA->>LP: 최종 속도 /cmd_vel
        LP->>SG: Joint Target
        SG->>DI: Safe Joint Command
        DI->>MCU: Actuator Command
    end
~~~

Teleop도 Locomotion Policy와 Safety Gateway를 우회하지 않는다. 조종 방식이
바뀌어도 하위 관절 제어와 안전 경로는 그대로 재사용한다.

### 5.3 Teleop heartbeat가 끊김

조이스틱 연결이나 Operator 통신만 끊겼고 Jetson–MCU 통신은 살아 있는 경우다.

~~~mermaid
sequenceDiagram
    participant OI as Operator Interface
    participant CA as Command Authority
    participant LP as AICV Locomotion Policy

    OI--xCA: Teleop heartbeat 중단
    CA->>CA: 입력 만료 감지와 이동 허가 회수
    CA->>LP: /cmd_vel = 0
    CA->>CA: /odom과 실기 축별 피드백으로 정지 확인
    CA-->>OI: Teleop command timeout
~~~

속도 0을 보냈다는 사실만으로 정지를 확정할 수 없다. 실측 상태가 없으면 정지 미확인으로
표시하고 이동을 계속 차단한다. 연결이 돌아와도 마지막 조종 입력을 재사용하지 않는다.

### 5.4 Jetson–MCU 통신이 끊김

Jetson에서 보낸 정지 명령도 전달되지 않을 수 있다. MCU가 자체 시계로 상위 명령을 만료시켜야 한다.

~~~mermaid
sequenceDiagram
    participant DI as Device Integration
    participant MCU as Embedded Control
    participant MOTOR as Motor Interface
    participant OI as Operator Interface

    DI--xMCU: Actuator command 중단
    MCU->>MCU: 상위 명령 만료 감지
    MCU->>MOTOR: 로컬 safe state 적용
    MCU-->>DI: 가능한 경우 watchdog fault 보고
    DI-->>OI: MCU communication fault
~~~

MCU는 자체 시계로 명령을 만료시킨다. 새로 검증한 유효 명령만 만료 시점을 갱신한다.
Jetson이 보내는 별도 heartbeat나 이전 명령의 재전송으로 구동을 연장하지 않는다.

### 5.5 관절 명령이 제한을 벗어남

~~~mermaid
sequenceDiagram
    participant LP as AICV Locomotion Policy
    participant SG as Software Safety Gateway
    participant CA as Command Authority
    participant OI as Operator Interface

    LP->>SG: Joint Target
    SG->>SG: limit·timestamp·유효성 위반 감지
    SG->>SG: 관절 명령 거부
    SG->>CA: Safety Fault
    CA->>CA: 이동 허가 회수
    SG-->>OI: 명령 거부 원인과 Fault
~~~

한계를 넘은 값을 임의로 잘라 보내면 큰 오류가 정상 명령처럼 보일 수 있다.
거부한 명령은 MCU에 전달하지 않는다.

### 5.6 센서 연결이 끊김

센서에 따라 영향을 받는 기능이 다르다. 자율주행에 필요한 LiDAR가 끊기면 Autonomous를
중단한다. 위치를 잃었거나 공통 필수 입력이 만료된 경우에는 Teleop도 차단한다.

~~~mermaid
sequenceDiagram
    participant SENSOR as Sensor Integration
    participant SG as Software Safety Gateway
    participant PR as Platform Runtime
    participant CA as Command Authority
    participant OI as Operator Interface

    SENSOR->>SENSOR: 데이터 지연·연결 단절 감지
    SENSOR->>SG: Sensor health = unavailable
    SENSOR->>PR: Sensor fault diagnostics
    SG->>SG: 센서 중요도와 허용 모드 확인
    SG->>CA: Autonomous 제한 또는 Safety Fault
    CA->>CA: Autonomous 허용 조건 재평가
    PR-->>OI: 센서 종류·중단 시간·영향 표시
~~~

센서별로 “고장 시 어떤 모드를 금지할 것인가”를 정해야 한다. 이를 코드 여러 곳에
흩어 놓지 않고 configuration과 safety requirement로 관리한다.

### 5.7 물리 E-stop이 눌림

물리 E-stop은 NC1 접점으로 접촉기 코일을 끊어 SW와 독립적으로 구동을 차단해야 한다.
NC2 접점은 버튼의 상태를 알려 준다. 접촉기 개방, 후단 전압과 몸체 정지는 각각 따로 확인한다.
실제 전력 차단을 확인할 근거가 없으면 ‘차단 미확인’으로 표시한다.

~~~mermaid
sequenceDiagram
    actor Operator as 운영자
    participant ESTOP as Hardware E-stop
    participant K as DC 접촉기
    participant MCU as STM32
    participant DI as Device Integration
    participant CA as Command Authority
    participant OI as Operator Interface

    Operator->>ESTOP: E-stop 누름
    ESTOP->>K: NC1으로 코일 전원 차단
    ESTOP-->>MCU: NC2 상태 변화
    MCU-->>DI: 버튼 상태와 관측 가능한 전원 피드백
    DI->>CA: 비상정지 입력 통보
    CA->>CA: ESTOP 전환 및 명령 차단
    DI-->>OI: 비상정지 입력과 실제 차단 확인 여부
    OI-->>Operator: 재가동 금지 및 점검 안내
~~~

E-stop 해제만으로 Autonomous에 복귀하면 안 된다. 하드웨어 reset, 원인 확인,
SW 상태 확인과 명시적인 재활성 요청을 거치는 복구 절차가 필요하다.

## 6. 시스템 시작 흐름

전원을 넣자마자 Autonomous로 시작하지 않는다.

1. Platform Runtime이 robot description과 configuration을 읽는다.
2. Sensor Integration과 Actuator Bridge를 시작한다.
3. MCU firmware version, 장치 연결, E-stop과 motor-enable 상태를 확인한다.
4. Time·TF와 calibration이 준비되었는지 확인한다.
5. Command Authority와 Software Safety Gateway를 활성화한다.
6. 대기 상태(`IDLE`)에서는 이동을 허용하지 않는다.
7. 실행 대상이 주행을 허용하고 필수 조건과 명시적 요청을 확인한 뒤에만 Teleop이나 Autonomous로 전환한다.

“프로세스가 실행되었다”와 “로봇이 움직일 준비가 되었다”는 같은 상태가 아니다.

## 7. 자주 헷갈리는 경계

### Command Authority와 Software Safety의 차이

- Command Authority: **누구의 명령인가?**
- Software Safety Gateway: **그 명령을 실행해도 되는가?**

### Device Integration과 Embedded Control의 차이

- Device Integration: Jetson에서 ROS 2 데이터와 장치 통신을 연결
- Embedded Control: MCU에서 관절과 motor를 실시간 제어

### Heartbeat와 Watchdog의 차이

- Command heartbeat: 명령 출처가 살아 있는지 Jetson에서 확인
- 상위 명령 만료 감시는 MCU가 마지막 유효 명령의 수명을 검사한다.
- MCU 자체 watchdog은 펌웨어 실행 정체를 감시한다. 통신 유실은 별도로 감지한다.

### Diagnostics와 Safety의 차이

- Diagnostics: 상태를 관찰하고 원인을 설명
- Safety: 그 상태를 근거로 명령을 차단하거나 Fault 전환을 요청

어떤 diagnostic이 어떤 mode와 명령을 차단하는지는 별도 계약이 필요하다.

## 8. 이 구조에서 지켜야 할 연결 규칙

1. Teleop과 Autonomous 명령은 MCU로 직접 갈 수 없다.
2. AICV Joint Target은 Software Safety Gateway를 우회할 수 없다.
3. actuator 명령을 MCU로 보내는 경로는 Actuator Bridge 한 곳으로 모은다.
4. 센서 SDK 데이터는 Device Integration에서 공통 데이터로 변환한 뒤 제공한다.
5. Software Safety fault는 Operator뿐 아니라 Command Authority에도 전달한다.
6. Jetson–MCU 통신 단절은 MCU local watchdog이 독립적으로 처리한다.
7. E-stop의 실제 차단은 SW와 독립적이며 SW는 상태 반영과 복구 절차를 담당한다.
8. 명령과 상태에는 source, timestamp, sequence 또는 동등한 추적 정보가 필요하다.

## 9. 아직 확정하지 않는 것

- 새 ROS 2 package와 node의 최종 이름
- 새 topic, service, action의 이름과 schema
- control·sensor·policy 실행 주기
- QoS, deadline, timeout의 정량값
- Joint Target의 기본 control mode
- Jetson–MCU CAN FD 통신의 세부 규격과 packet format
- fault별 clamp·reject·hold·torque-off 정책
- 센서 fault별 허용 운용 모드
- 실제 복구와 재활성 절차

이 항목은 시스템 요구사항, 팀 간 인터페이스, 기체 위험 분석과 PoC 시험 결과를
근거로 확정한다. 지금은 구현 기술보다 책임과 데이터 의미를 먼저 고정한다.

## 10. 다음 문서로 이어갈 내용

1. 팀 경계별 Interface Control Document
2. 공통 데이터 사전과 ROS 2 interface 초안
3. Mode와 Fault state machine
4. Jetson–MCU command·telemetry protocol
5. sensor·command·communication fault 대응표
6. [개발 계획](./patrol-acceptance.md)에 따른 BENCH 관측과 MOCK·SIM 병행 시험, 독립 차단 검증, 고정 기체 및 저속 실기 시험 기록
