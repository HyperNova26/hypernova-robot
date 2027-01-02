<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M39 · HYPER v1 코드 계층 분리

2027-01-01 · 기준 커밋 `9f1a162` · [실행 계약](./m38-hyper-contracts.md) · [시스템 인수 조건](./firmware-system-acceptance.md)

**HYPER 한 대에서 배선, 센서 입력, 보행 정책, 순찰 로직을 각각 바꿀 수 있도록 수정 범위를 구분한다.**
Jetson Orin Nano, STM32G474RE, 12축 GO-M8010-6과 IF-12 v1을 유지한다.
[기준 인터페이스](./single-robot-patrol.md)의 상태·명령 메시지, 승인·취소 절차, 축 순서와 운용 한계는 그대로 사용한다.

[M44 인수인계](./m44-handoff.md)에 기본·통합 실행 명령을 정리했다. 수정 위치는 L3와 원격 관제까지 반영했다. 아래 한 주기 예시와 시험 기록은 당시 빌드를 기준으로 읽는다.

## 변경할 때 먼저 볼 코드

| 변경 | 수정 위치 | 변경 후 확인할 경계 |
| --- | --- | --- |
| L3 배선·수신 진단 | [L3 핀 생성기](../../firmware/hn_control/m46_pins/generate.py)와 [수신부](../../firmware/hn_control/l3_rx/) | [단일 다리와 12축 검사](./m46-l3-observer.md)를 분리한다. 3축 진단 성공으로 이동 허가를 발급하지 않는다. |
| PCBA·R7 GPIO 핀 변경 | [설계별 핀 표와 생성기](../../firmware/hn_control/m43_pins/) | 설계 판본·예약선·충돌·미확인 입력을 대조하고 [수신 묶음](./m43-device-readiness.md)을 두 보드 모두 재검사 |
| 위치 상실과 승인 | [독립 관측](../../ros_pkgs/hn_patrol/hn_patrol/absolute_fix.py), [복구 상태](../../ros_pkgs/hn_patrol/hn_patrol/recovery.py), [관제](../../ros_pkgs/hn_gateway/hn_gateway/recovery_gateway.py) | 위치 확인·경로 승인 분리, 보류 중 영속도, 세션 해제와 재기동 시 승인 폐기 |
| 같은 보드에서 다리별 UART 연결 변경 | [보드 매핑](../../firmware/hn_link/src/mapping.c)과 구성 ID | 호스트와 MCU가 같은 매핑으로 정방향·역방향 조회. [독립 기대값](../../ros_pkgs/hn_device_protocol/test/test_mapping.cpp)으로 포트와 24개 시험 슬롯 확인 |
| 장치 상태 해석, 선택 계측 추가 | [피드백 변환](../../runtime/hn_runtime/feedback.py)과 해당 수집부 | 세션·순번·CRC·측정 시각이 맞는 STATUS 1개와 FB 4개만 채택. 미측정은 `None`, 0과 구별 |
| 몸체·지형 센서 입력 변경 | [SensorPort와 관측 변환](../../runtime/hn_runtime/observation.py) | 단위·시각·형상과 갱신 주기를 검사한 뒤 축 순서를 변환. 관측 실패 시 이전 결과 폐기 |
| 보행 정책 변경 | [정책 세션](../../policies/hn_policy/session.py)과 실행기에서 전달하는 정책 생성 함수 | 정지 확인, 세대 교체, `reset`과 `act`, 12축 위치·게인·[공통 한계](../../policies/hn_policy/limits.py) 확인 |
| 자동·수동 전환 또는 만료 조건 변경 | [소유자 검사](../../runtime/hn_runtime/motion.py), [잔여 시간](../../ros_pkgs/hn_patrol/hn_patrol/control.py), [호스트 제어](../../runtime/hn_runtime/supervisor.py) | 수동 키를 놓은 세대의 재사용 금지. 추론 전후 모두 원래 기한 유지 |
| 통로 폭·우회와 재진입 | [경로 계산](../../ros_pkgs/hn_patrol/hn_patrol/corridor_geometry.py), [스캔 처리](../../ros_pkgs/hn_patrol/hn_patrol/patrol_scan.py)와 [임무 조립](../../ros_pkgs/hn_patrol/hn_patrol/sim_mission.py) | 계산은 임무 상태를 변경하지 않는다. 경유지·통로·장애물과 재진입 방향을 검사한다. |
| 재개·조기 귀환 승인 | [순찰 실행기](../../ros_pkgs/hn_patrol/hn_patrol/corridor.py) | 제안과 승인 시 같은 실행·판본·구간을 대조한다. 남은 순찰과 귀환의 소요량, 승인값과 종료 결과는 따로 검사한다. |
| 화면·명령 형식 | [공통 필드 검사](../../ros_pkgs/hn_gateway/hn_gateway/protocol.py)와 [게이트웨이](../../ros_pkgs/hn_gateway/hn_gateway/gateway.py) | 로컬과 원격에서 같은 요청을 수락한다. 세션과 요청 ID, 큐 판본, 수동 조종권은 로봇 측에서 재검사한다. |
| 관제 연결·배포 주소 | [중계 및 기체 공통 처리](../../runtime/cloud/common.py)와 [배포 설정](../../runtime/cloud/profiles/) | 정지와 키 해제를 먼저 처리한다. 재접속으로 이전 조종권이 살아나지 않는지 확인한다. |
| 관절 이력과 보고서 | [저장·조회 형식](../../ros_pkgs/hn_patrol/hn_patrol/blackbox.py)과 [원시 재생](../../tools/m47_sim/replay.py) | 실행별 주기와 누락 수를 확인하고 12축 목표·관측을 버스 기록과 대조한다. |

실제 GPIO 핀과 DMA 설정은 실기 드라이버에서 확인할 영역이다. 포트 매핑에 넣은 영점·방향·감속비는 합성 시험값이다.
안전에 필수인 센서나 기존 필드의 단위·의미를 바꿀 때는 양쪽 계약과 누락·지연·미지원 판본 시험을 함께 갱신한다.

## 한 주기의 제어권

1. 최종 속도 판정기가 허가한 명령을 수신한다. `MotionOwner`는 자동·수동 전환, 방향 변경과 정지 조건을 확인한다.
   `motion_budget`은 운영자, 속도, 수동 입력 중 가장 먼저 끝나는 기한과 원본 상태 시각을 대조한다.
2. [SIM 연결부](../../firmware/hn_control/test/m35_drive.py)가 호스트 입력을 `ControlWindow`로 옮긴다.
   [가상 장치](../../firmware/hn_control/test/m38_feedback.py)는 R7 시험 세션과 브리지 응답을 확인한다.
   [가상 센서](../../firmware/hn_control/test/m35_observation.py)가 MuJoCo 상태와 LiDAR 입력을 제공한다.
3. `Supervisor`는 직전 주기 피드백을 받아 정지 자세 또는 보행 제안을 계산한다.
   첫 자세와 정지 복귀는 호스트가 담당한다. 정지 표본 401개와 새 세대를 확인한 뒤 정책을 설치하고, 설치 후 새 관측과 새 허가를 요구한다.
4. [수신부](../../ros_pkgs/hn_patrol/hn_patrol/guarded_sim_nav.py)가 철회와 전송을 같은 잠금으로 직렬화한다.
   송신 직전 제안과 원본 상태·기한을 재검사해 23~40 ms만 전달한다. 전송 함수는 한 번만 유효하며 수신부 호출이 끝난 뒤에는 사용할 수 없다.
5. 전송 시작 전 최종 거부 네 종류만 `FinalVeto`로 구분한다. 전원 감시가 켜진 SIM에서 이때만 MCU의 자세 유지 가능성을 검사한다.
   전송이 시작된 뒤의 오류에는 이 경로를 사용하지 않는다. 기체 지지와 재출발은 [M37 판정](./m37-fault-stop.md)을 유지한다.

호스트 제어는 시험 파일, ROS 노드, MuJoCo, 관제 모듈을 가져오지 않는다.
정책 모듈도 오프라인 한계 검사 도구를 가져오지 않는다. [계층 시험](../../runtime/test/test_m39_layers.py)이 이 의존 방향을 검사한다.
프로세스 시작, 지도·가상 센서 준비, MCU 브리지와 물리 재생은 SIM 실행기에 남는다. Jetson 실기 서비스와 핀 드라이버는 이번 검증 범위 밖이다.

## 재현

저장소 루트에서 [통합 SIM 준비](./m36-integrated-patrol.md)와 [펌웨어 시험 준비](./m37-fault-stop.md)를 적용한다.
첫 명령은 ROS와 MuJoCo 없이 실행한다. 통합 시험은 비어 있는 로컬 ROS 도메인과 Fast DDS를 사용한다.

~~~bash
PYTHONPATH=runtime:policies:ros_pkgs/hn_patrol python3 -B -m pytest -q -p no:cacheprovider \
  runtime/test firmware/hn_control/test/test_m39_feedback.py
bash firmware/hn_control/test/verify_runtime.sh --contracts --arm
bash ros_pkgs/hn_patrol/test/verify_sim.sh --m39
~~~

`--m39`는 M38의 판정 시험과 M36의 `patrol` 시나리오를 재사용한다. 출력 디렉터리의 이름도 해당 시나리오를 따른다.
현재 소스, 추출한 인터페이스와 실행 파일은 [재생 명세](../../ros_pkgs/hn_patrol/test/m32_bundle.py)에 고정한다.

## 검증 결과

- 호스트 제어·계층 시험 13건과 [피드백·관측 시험](../../firmware/hn_control/test/test_m39_feedback.py) 11건을 통과했다.
  전송 함수 재사용, 무전송, 전송 전·중·후 같은 오류가 발생한 경우를 구분했다.
- M38에서 저장한 순찰을 새 제어 코드와 계측 빌드로 재구성했다. 5,125주기, IF-12 프레임 46,130개, 모터 명령과 응답 각각 61,500개를 확인했다.
  [감사 결과](../../ros_pkgs/hn_gateway/test/m36_audit.py)는 이전 파일과 바이트 단위로 일치했다. 이 비교는 새 순찰의 자체 재생과 별도로 수행했다.
- 정책 교체와 거부 조건 13건의 원본·계측 빌드 결과가 일치했다. 기존 학습 정책 4999에서 운용 한계를 넘은 목표는 `TARGET_LIMIT`로 거부했다.
- M38의 명령 판정과 새 `MotionOwner`에 소유 상태 16종, 명령 45종, 세대 4종과 수동·정지·회전·횡이동·종료 조건을 조합해 입력했다.
  92,160가지에서 허용 940건, 보류 2,988건, 거부 88,232건과 다음 소유 상태가 일치했다.
- PCBA와 R7 각각 397주기에서 모터 명령·응답과 관절 궤적이 일치했다. 이전 입력을 재생한 호스트의 명령 묶음 410개와 로그도 M38과 일치했다.
  Cortex-M4 CPU 에뮬레이션의 16개 결과 단어, M37 정지 시험 15건, M38 배선·정책·고장 보고서도 이전과 같았다.
- 관제·순찰 시험 1,737건과 웹 시험 26건을 통과했다. Fast DDS에서 안전 판정 거부 조건 8개를 주입했을 때 진단 문구만으로 받은 허가는 0건이었다.

### 새 순찰과 보류 기록

첫 실행은 두 번째 임무의 W3 접근 중 4,192번째 주기에서 보류됐다. Nav2가 같은 세대 6에서 전진 0.04 m/s를 후진 0.04 m/s로 바꿨다.
직전과 해당 시점의 명령을 M38 및 M39 제어부에 각각 입력해 두 버전 모두 `UNSUPPORTED_MOTION`으로 거부하는 것을 확인했다.
거부부터 종료까지 495주기 동안 새 보행 명령은 없었다. 고장 상태에서는 정지 확인이 성립하지 않아 종료 검사도 실패했다.
[회귀 시험](../../runtime/test/test_m39_layers.py)은 정지와 새 세대 중 하나라도 빠지면 방향 전환을 거부하는 조건을 고정한다.

두 번째 실행에서는 W3 점검 후 마지막 귀환 중 4,710번째 주기에 같은 세대 7에서 후진 0.04 m/s를 전진 0.04 m/s로 바꾸려 했다.
두 버전 모두 거부했다. 종료까지 494주기 동안 새 보행 명령은 없었고 정지 확인은 완료되지 않았다.
두 건 모두 주행 중단으로 집계한다. 목표 근처의 방향 전환과 고장 시 정지 확인을 반복 운행 검증에서 별도로 다뤄야 한다.

세 번째 실행은 두 임무와 점검 세 곳, 수동 개입 64주기, 우회 재승인, 선충전과 귀환을 완료했다.
5,008주기에서 모터 명령·응답 각각 60,096개, CRC 오류 0건이었다. 충전소와 최종 거리 10.01 cm, 잔량 12.57%, 정지 판정은 `SUPPORTED`였다.
ASan·UBSan 빌드의 물리 재생이 일치했고 SQLite 재기동 두 번 모두 이전 주행 권한이 복원되지 않았다.

**세 실행은 동일한 빌드 명세를 사용했고 한 번 완주했다.** 계층 분리와 기존 동작 재현을 확인했다. 반복 운행 안정성은 미통과다.
전원·인터록·지속 통신 오류를 주입한 별도 고장 4건은 모두 재출발이 차단됐으나 기체 지지는 모두 `UNSAFE`였다.
F15 전체, 학습 정책의 보행 품질과 실물 구동은 승인하지 않는다.
