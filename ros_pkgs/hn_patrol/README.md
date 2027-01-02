<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# hn_patrol · HYPER 한 대의 순찰과 충전

[인수 조건](../../docs/architecture/patrol-acceptance.md)의 M5·M8~M20과 M24~M27, M32~M36과 M38~M42에서 같은 승인 경로·실행 ID 규칙을 사용합니다.
실물 CAN, STM32와 모터에 연결하는 코드는 없습니다.

| 실행 | 확인하는 동작 | 시험 경계 |
| --- | --- | --- |
| [웹 관제](../hn_gateway/README.md)와 MOCK | 캠퍼스 v3의 경로 승인, 예약·대기열, 가상 충전, 수동 개입, 사건·재생·인계서 | 격자 지도와 모의 평면 이동입니다. 카메라·점검 결과·충전 신호는 합성 입력입니다. |
| [M5 ROS 2 SIM](test/ros_patrol.py) | 실제 Nav2 제어·복구 서버, M1 판정, M3 제어권, 가상 BMS, 정지·취소·재합류 | 독립 시험 코드가 앱 응답과 수동 입력을 생성합니다. |
| [M8 웹과 Nav2](../hn_gateway/README.md#m8-웹과-nav2-연결) | 웹 대기열 → Nav2 자동 추종 → 모의 점검·귀환 → 같은 화면에서 결과 조회 | 합성 지도와 SimNav 평면 운동학입니다. 조종 탭의 응답 시각으로 허가를 제한합니다. |
| [M9 캠퍼스와 Nav2](../hn_gateway/README.md#m9-캠퍼스-v3와-nav2-연결) | 캠퍼스 v3의 기본·지형 금지층 대조, 전역 비용지도 갱신 감시, 웹 순찰·보류와 실행별 검증 기록 | v3 격자 위에서 평면 이동을 모의합니다. 충전·점검 신호는 합성 입력입니다. |
| [M10 캠퍼스 3D 보행](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 12축 MuJoCo 보행 → 몸체·LiDAR 피드백 → Nav2 추종과 점검·귀환, 고장 후 정지 | 게이트웨이 함수를 직접 호출합니다. 원본 4999의 차단 시험과 보정한 목표를 쓰는 비교 시험을 분리합니다. |
| [M11 장거리와 장애 대응](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 장거리 경로별 이탈·도착 오차, 이동체 횡단과 재개, 위치 관측 불일치 | M10의 보정 모드에서 실시합니다. 이동체는 가상 광선으로 관측하며 지면 및 기존 장애물과의 가림을 계산합니다. |
| [M12 반복 주행과 복합 장애](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 단거리와 도서관 왕복 반복, 횡단 중 전역 비용지도 유실 | 별도 SIM 추종 설정에서 각 실행의 주행 허가·통로·정지를 재검사합니다. |
| [M13 환경 변화와 명령 지연](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 마찰·하중·자이로 잡음·통신 지연을 개별 및 복합 시험 | 지연 메시지를 기존 수신기에서 판정하고 같은 세대의 재출발을 검사합니다. |
| [M14 자체 접촉과 주행 허가 만료](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 물리 단계별 메시 비교와 수신기 만료 시각 검증 | 만료를 확인한 주기에 목표를 취소하고 통신 복구 뒤 재시작을 차단합니다. |
| [M15 도착 후 정지와 반복 주행](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 도착 확인 단계의 정지 자세 전환과 단거리·도서관 반복 | 매회 경로와 방문 기준을 적용하고 800 Hz 물리 재생으로 정지 구간별 관절 한계 초과를 집계합니다. |
| [M16 귀환 회전과 관절 추종](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 귀환 직후 제자리 회전과 전진 전환 | 수신 명령과 적용 입력, 발 접촉 및 관절별 한계 초과를 대조합니다. |
| [M17 충돌 형상과 상태 갱신](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 몸통·허벅지 충돌 형상 분할과 ROS 상태 수신 보충 | 원본 표면 보존, 실제 교차 검출, 주행 중 자체 접촉과 상태 만료를 검사합니다. |
| [M18 Fast DDS와 제어 API](../../docs/architecture/patrol-scenarios.md#fast-dds와-제어-주기) | 동기·비동기 발행의 자원·지연 측정과 제어권 인계 | 각 주행의 RMW·QoS·정지 기록을 확인하고, 자동 주행과 수동 조종의 유효한 입력만 같은 함수로 전달합니다. |
| [M19 상태 지연과 허가 만료](../../docs/architecture/patrol-scenarios.md#fast-dds와-제어-주기) | 보행 입력 직전에 상태 시각과 원래 허가 기한을 확인 | 순찰 상태 수신이 끊기거나 허가가 만료되면 해당 주기에 0을 적용하고 목표를 취소합니다. |
| [M20 연속 순찰과 자동 충전](../../docs/architecture/patrol-execution.md#3-에너지-판단) | 예약 두 건과 두 번째 출발 전 충전을 한 번의 기동으로 실행 | 첫 복귀·정지 이후에만 다음 항목을 선택합니다. 충전 정체 시 분리 후에도 후속 예약은 대기합니다. |
| [M24 웹 관제와 3D 수동 조종](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 전정대 순찰 중 수동 인계와 재개, 사전 충전 후 도서관 왕복, 정체 시 보류 | M9 평면 SIM 전용입니다. 3D 모의 시점과 50 Hz 입력 기록을 사용합니다. |
| [M25 센서 순찰](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 모의 주행거리계·자이로·3 m LiDAR, 통로 차단, 경고등 판정과 알림 | 캠퍼스 평면 SIM의 센서 추정값만 주행에 전달합니다. 기체 참값은 사후 대조에 씁니다. |
| [M26 3D 통합](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 웹, Fast DDS, Nav2, 펌웨어와 캠퍼스 MuJoCo를 한 기체로 연결 | `--m26`은 전정대 직선 왕복과 고장 3종을 실행합니다. `--m26 soak`은 별도 부하 시험입니다. |
| [M27 기능 인수](../../docs/architecture/patrol-acceptance.md) | F01~F20의 MOCK·SIM 정상과 고장 기록, 승인 판본을 대조 | `--m27`은 시뮬레이션만 실행합니다. 고장 재현 성공과 인수 통과를 구분합니다. |
| [M27.1 고장 시 지지](../../docs/architecture/firmware-system-acceptance.md) | 모터 제동과 가상 수동 지지 장치를 비교 | `--m27-1`은 독립 지지 여부와 재출발 금지를 별도로 검사합니다. |
| [M32 전체 시스템 통합](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 두 예약 임무와 충전, 중도 복귀·통행 차단, 횡단과 수동 인계, 모터 CRC | `--m32`는 단거리 시험 경로 두 개와 12축 SIM을 연결합니다. 실물 구동과 원본 정책은 미승인입니다. |
| [M33 순찰 운용](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 우회·재위치 추정·경로 재승인, 모의 카메라와 6방향 보행 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m33`으로 네 가지 관제 시험과 별도 통로·보행 시험을 실행합니다. |
| [M34 실물 연결 전 검증](../../docs/architecture/patrol-acceptance.md) | 단거리 순찰과 예외 6개, 임무별 저장소 복구 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m34`로 실행합니다. 이전 기록까지 대조하려면 `bash tools/m34_sim/verify_sim.sh`를 사용합니다. |
| [M35 정책 통합](../../docs/architecture/control-interfaces.md#정책을-교체할-때-지킬-계약) | 12축 정책 교체와 허가·관측·관절 한계 검사 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m35`로 자동·수동 인계, 선충전과 두 임무, 모터 오류를 검증합니다. |
| [M36 12축 통합 순찰](../../docs/architecture/patrol-scenarios.md#시나리오별-판정) | 경로 편집, 스캔 폐쇄 감지, 수동 개입과 우회, 연속 두 임무 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m36`으로 다섯 가지 시험을 실행합니다. `--m36 --serve`는 승인 전 예제 두 개를 열며 기본 포트는 8836입니다. |
| [M38 실행 계약](../../docs/architecture/control-interfaces.md) | 안전 판정 거부, 진단 분리와 기존 12축 통합 순찰 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m38`로 빈 로컬 도메인에서 독립 판정과 `patrol`을 차례로 실행합니다. |
| [M39 코드 구조](../../docs/architecture/control-interfaces.md#변경할-때-먼저-볼-코드) | 관제·순찰·보행·장치 분리 후 통합 순찰과 재기동 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m39`로 계층 검사와 M38의 동일한 판정·순찰 시나리오를 실행합니다. |
| [M40 반복 순찰](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택) | 3회 순찰의 목표별 정지와 권한 복구 차단 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m40`은 연속된 로컬 도메인 3개를 사용하며 계측 재생·DB 재기동까지 검증합니다. |
| [M41 최종 통합 인수](../../docs/architecture/patrol-acceptance.md) | 정상 3회와 예외 4회, 정지·재기동·입력 검증 | `bash tools/m41_sim/verify_sim.sh`로 가상 MCU와 통합 검사를 실행합니다. 로컬 ROS 도메인 7개를 순차 사용합니다. |
| [M42 위치 복구](../../docs/architecture/patrol-execution.md#6-위치-유실과-재승인) | 위치 단독 보류, 두 단계 승인과 측정 불일치 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m42`로 두 예외와 기존 순찰을 확인합니다. |
| [M48 재기동과 현장 인계](../../docs/architecture/patrol-scenarios.md) | 사전·중도 충전 도중 전원 단절, 같은 임무 재개와 강제 종료 복구 | [AttendedPatrol](hn_patrol/attended.py)은 별도 DB에서 동작합니다. 로컬 MOCK이 현장 기록과 재기동 장치 관측을 따로 제공합니다. |
| [MuJoCo 재생](test/physics_replay.py) | SIM의 최종 속도 명령을 4999 정책에 넣고 물리 응답과 관절 목표를 기록 | 합성 평지에서 정책은 물리 관측을 받습니다. Nav2에 물리 위치를 되돌려 재계획하는 시험은 별도입니다. |

## MOCK 로컬 관제 시작

저장소 루트에서 Python 3.12, NumPy, SciPy, Pillow, PyYAML을 사용할 수 있어야 합니다.

~~~bash
export PYTHONPATH="ros_pkgs/hn_gateway:ros_pkgs/hn_patrol${PYTHONPATH:+:$PYTHONPATH}"
python3 -B -m hn_gateway --demo --map "$HOME/hypernova-data/nav2_v3" --speed 4
~~~

[로컬 화면](http://127.0.0.1:8795/)에서 조종권을 요청한 뒤 두 경로를 차례로 대기열에 추가하고 **자동 실행 켜기**를 누릅니다.
기본 데이터베이스는 메모리에서만 유지됩니다. 재기동 시험에는 새 파일을 `--db`로 지정합니다. 합성 지도만 사용할 때는 `--map`을 생략합니다.

- 첫 번째 예시는 전정대 가상 충전소에서 출발해 두 지점을 거치는 약 12 m 순환입니다.
- 두 번째 예시는 AI팀의 목표점 (21.9, 184.4) m를 거쳐 돌아오는 약 258 m 경로입니다. 두 장소 이름은 시연용이며 실제 건물 입구는 확인하지 않았습니다.
- v3에서 가상 잔량 55%로 시작하면 첫 임무 후 약 52.2%입니다. 두 번째 임무에는 예비량 포함 약 62.0%가 필요합니다. 충전 한 건을 먼저 수행하고 분리가 확인되면 출발합니다.
- 지도는 [AI팀 77df714](https://github.com/HyperNova26/hypernova-robot/tree/77df714/sim_scenes/pair360_v3/nav2)의 완성본을 그대로 읽습니다. `map.yaml`·`map.png`와 `keepout_mask.yaml`·`keepout_mask.png` 네 파일이 필요합니다. 출처는 PAIR360 (Kim et al., IEEE RA-L 2024, ODbL 1.0) 및 팀 촬영본(2026-11-15)입니다.

## 처리 원칙

1. [지도와 승인](hn_patrol/route.py)에서 `pair360_map`의 0.1 m 격자와 마스크를 검사합니다. 금지·미확인·지도 바깥을 차단하고 몸체 반경 0.55 m에 격자 대각선과 1/4칸 여유를 둡니다. 통과할 수 없는 부분만 A*로 보정합니다. 충전소는 (−48.46, 119.61) m입니다. `sim_nogo` 파일이 있으면 추가 제한층으로 검사합니다.
2. [임무 저장소](hn_patrol/queue.py)는 경로 ID, 판본, 지도, 방문 순서와 형상, 귀환 뒤 충전소 접근 경로에 승인을 묶습니다. 수정 시 재승인을 요구하고 기존 대기 항목·예약을 취소합니다. 실행 중인 판본은 수정할 수 없습니다. 희망 출발 시각은 UTC 초로 저장하고 요일은 한국 시각으로 계산합니다.
3. [SQLite 기록](hn_patrol/store.py)은 파일마다 한 프로세스만 열 수 있습니다. 요청 ID와 내용, 실행 중 한 건, 예약별 시각, 원인별 미종료 충전 한 건을 검사합니다. 전이를 커밋한 뒤에만 목표를 전달합니다. 저장에 실패하면 목표를 철회합니다. 재기동 뒤에는 미실행 반복분을 기록하고 운영자의 재활성 요청을 기다립니다.
4. [실행기](hn_patrol/engine.py)는 출발과 주행 중에 남은 경로, 점검과 귀환 뒤 접근 비용을 합산합니다. [모의 계수](hn_patrol/energy.py)는 1 m 및 점검 한 번당 각각 0.2%p, 예비량은 10%p입니다. 충전소로 이동할 에너지도 부족하면 현장 개입을 요청합니다. 완충으로도 부족하면 임무를 보류합니다.
5. 중도 충전은 기존 목표 철회, 정지, 승인 경로를 따라 복귀, 안착, 전류·잔량 증가, 종료·분리를 확인합니다. 원래 실행 ID와 마지막 점검을 보존하고 명시적 재개 전에는 후속 임무도 기다립니다. 조기 귀환은 가상 충전소로 복귀한 뒤 취소로 종료합니다.
6. 성공 응답 뒤 위치 반경과 지정 방향, 안정 정지를 따로 확인합니다. 점검은 실행 ID·시도 번호·목표 ID가 모두 맞아야 반영합니다. 장애물이 3초 이상 지속되거나 5초 넘게 진행이 없으면 보류합니다. 복구 시 현재 구간의 0.50 m 통로에 합류할 수 있어야 합니다. 다른 구간으로 우회하려면 수정·재승인이 필요합니다.

### M7에서 확인하는 시각과 상태

- 장애물이 있으면 일반 주행, 충전 복귀 전 제동, 경로 재합류에서 새 이동 목표를 만들지 않습니다.
- 점검 결과의 수신 기한은 점검 시작부터 10초 미만입니다. 정상·이상 판정은 같은 실행의 점검 시작 이후, 수신 시각 이내에 촬영한 `captured_at`이 필요합니다. 최신 위치·정지 관측은 시험 시계와 호스트 단조 시계에서 모두 200 ms 미만이어야 합니다. 늦게 도착하면 거부 사건을 남기고 미확인으로 보류합니다.
- 목표 잔량 도달과 종료 요청을 별도로 기록합니다. 충전 신호가 꺼져야 `ended_at`을 기록합니다. 전류가 다시 감지되면 종료 기록을 무효화합니다. 충전 신호가 꺼지고 안착이 해제돼야 `separated_at`을 기록합니다.

### M9 캠퍼스 SIM 기동과 운행 중 검사

2D MOCK은 지도와 keepout으로 실행할 수 있습니다. 캠퍼스 SIM은 지형 제한층과 Nav2가 발행한 전체 전역 비용지도도 필요합니다.
`CampusMap.load(map_dir, sim_nogo_yaml=terrain_yaml)`에 기준 도구의 `sim_nogo.yaml` 경로를 지정합니다. PGM 값 0은 차단하고 205는 원래 지도의 판정을 유지합니다.
`Patrol(db, campus, mode="SIM", nav2_costmap=grid)`에서 `grid`는 Nav2 활성화 후 받은 `nav_msgs/OccupancyGrid`입니다.
좌표계·격자·금지 칸·충전소를 대조한 뒤 DB를 엽니다. `patrol.nav2_check`에는 지도 판본, 비용지도 해시, 측정 시각과 대조한 칸 수가 있습니다.

M9는 [캠퍼스 입력 준비](test/campus_runtime.py)에서 로컬 원본을 읽고 임시 디렉터리에 복사합니다. v3 지도·기본 마스크와 지형 PGM의 해시, 각 YAML의 격자와 좌표계를 확인합니다. 입력이 없거나 판본이 다르면 기동을 중단합니다.

1. `HN_DATA_DIR`의 기본값은 `$HOME/hypernova-data`입니다. 그 아래 `nav2_v3/`에 위의 지도·마스크 네 파일, `pair360_map_v3/derived/nav2_sim_nogo/`에 `sim_nogo.yaml`과 `sim_nogo.pgm`이 필요합니다. `SOURCE_COMMIT`이 있으면 원본 커밋과 대조합니다.
2. [비용지도 검사기](hn_patrol/campus_guard.py)는 `/global_costmap/costmap`에서 전체 격자를 받아 기본 금지층과 모의 지형 금지층이 모두 차단됐는지 확인합니다. 지형층이 기본 금지 구역 밖의 도로도 추가로 차단해야 합니다.
3. 운행 중에는 전역 비용지도 발행자, 관측 시각과 수신 경과를 계속 확인합니다. [평면 시뮬레이터](test/planar_world.py)는 현재 위치와 다음 이동 위치에서 몸체가 차지할 영역도 검사합니다.
4. 기동 검사 후 발행자가 바뀌거나 격자가 불일치하거나 관측이 만료되면 이동 허가를 회수합니다. 이전 목표 취소와 정지를 확인하고 재개를 차단합니다. 이때는 실행 기록을 저장한 뒤 새 SIM을 기동해 다시 검사합니다. 일반적인 웹 일시정지는 안정 정지와 명시적 재개로 처리합니다.

[M9 설계와 시험](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)에 실행 시작 시 기록된 비용지도와 운행 중 차단 사건의 확인 방법을 정리했습니다.

## 12축 순찰에서 보드와 보행 정책 선택

`--board`와 `--policy`를 시험 이름 앞에 지정한다. 기본값은 `R7`과 `CampusTrot`이다.
두 옵션 모두 고정된 목록에서만 선택할 수 있다. 실물 출력 모드는 제공하지 않는다.

~~~bash
ROS_DOMAIN_ID=60 bash ros_pkgs/hn_patrol/test/verify_sim.sh --board L3_SIM --m36 patrol
ROS_DOMAIN_ID=60 bash ros_pkgs/hn_patrol/test/verify_sim.sh --board L3_SIM --m48
ROS_DOMAIN_ID=60 bash ros_pkgs/hn_patrol/test/verify_sim.sh --board L3_SIM --policy OmniTrot --m42 recover
ROS_DOMAIN_ID=60 bash ros_pkgs/hn_patrol/test/verify_sim.sh --board L3_SIM --policy HYPER4999 --route12
~~~

- 첫 시험은 단거리 두 임무를 수행하고 새로 기록한 주행을 별도 빌드로 재생한다.
  두 번째 시험은 로컬 WSS 관제에서 위치 복구·불일치, 단거리 순찰과 세 종류의 연결 단절을 다룬다.
  같은 ROS 도메인에서 시험은 하나씩 실행한다.
- `L3_SIM`은 제어 시험 전용 식별자 `0x84`를 사용한다. 초기 정립 이후에는 직전 IF-12 관측이 필요하다.
  선택한 보드, 정책, 소스, 실행물은 `m32-inputs.json`과 `m32-build.json`으로 대조한다.
  [STM32 및 ARM64 수신 전용 검증](../../tools/m46_sim/README.md)은 별도로 실행한다.
- `HYPER4999`는 고정한 학습 모델을 그대로 평가한다. 보행 목표가 관절 계약을 벗어나면 목표를 거부하고
  임무를 보류한다. `--route12`에서 안전 정지가 확인돼도 두 임무를 완주하지 못하면 종료 코드는 실패다.
  이 경우 `route12/route12.json`의 `veto_shutdown`과 `post_hold_motion`을 확인한다.
- 새 차단이 발견되면 관련 우회 검토가 갱신된다. 3 m 안에서 장애물 범위 전체를 통과한 광선이
  0.5초 동안 연속 확인된 구역만 센서 차단 목록에서 해제한다. 관측 누락이나 위치 상실 중에는
  재개통을 추정하지 않는다. 운영자 지정 차단은 센서에 의해 해제되지 않는다.

## 재현 시험

저장소 루트에서 아래 명령 중 필요한 시험을 선택합니다. `verify_sim.sh`는 먼저 pytest와 IPv4 루프백을 사용해 두 패키지를 검사합니다.
v3 자료가 없으면 일부 단위 시험을 건너뜁니다. `--campus`와 `--campus --serve`는 v3 자료와 지형 제한층이 모두 있어야 실행됩니다.

~~~bash
bash ros_pkgs/hn_patrol/test/verify_sim.sh --mock
ROS_DOMAIN_ID=91 bash ros_pkgs/hn_patrol/test/verify_sim.sh
ROS_DOMAIN_ID=91 bash ros_pkgs/hn_patrol/test/verify_sim.sh --physics
ROS_DOMAIN_ID=35 bash ros_pkgs/hn_patrol/test/verify_sim.sh --web
ROS_DOMAIN_ID=36 bash ros_pkgs/hn_patrol/test/verify_sim.sh --serve
ROS_DOMAIN_ID=37 bash ros_pkgs/hn_patrol/test/verify_sim.sh --campus
ROS_DOMAIN_ID=38 bash ros_pkgs/hn_patrol/test/verify_sim.sh --campus --serve
ROS_DOMAIN_ID=41 bash ros_pkgs/hn_patrol/test/verify_sim.sh --gait
ROS_DOMAIN_ID=44 bash ros_pkgs/hn_patrol/test/verify_sim.sh --gait-stress
ROS_DOMAIN_ID=51 bash ros_pkgs/hn_patrol/test/verify_sim.sh --gait-repeat
ROS_DOMAIN_ID=61 bash ros_pkgs/hn_patrol/test/verify_sim.sh --gait-robust
ROS_DOMAIN_ID=70 bash ros_pkgs/hn_patrol/test/verify_sim.sh --gait-robust library
ROS_DOMAIN_ID=12 bash ros_pkgs/hn_patrol/test/verify_campus.sh
~~~

- [캠퍼스 비용지도 시험](test/verify_campus.sh)은 v3 네 파일과 별도 로컬 도메인 하나, Jazzy의 map server, costmap filter, planner와 NavFn 플러그인이 필요합니다. 임시 디렉터리에 합성 지형 한 칸만 추가해 반영·누락을 비교합니다. 원본 지도는 읽기만 하며 주행 목표를 보내지 않습니다.
- 기본 시험은 ROS 2 Jazzy, colcon, Fast DDS, Nav2의 controller, behaviors, lifecycle manager, regulated pure pursuit와 메시지 패키지를 사용합니다. 별도 설치 경로는 `HN_NAV2_PREFIX`에 지정합니다. 시작 번호부터 연속 네 개의 전용 로컬 도메인이 필요합니다.
- M8·M9는 각각 비어 있는 전용 로컬 도메인 하나를 사용합니다. `--web`은 합성 지도에서 지연된 응답과 HTTP 순찰을 시험하고 `web_trial.json`과 `web.log`를 남깁니다. `--serve`는 [합성 SIM 관제](http://127.0.0.1:8796/) 서버를 시작합니다.
- M9는 위의 기본 의존성에 더해 map server, costmap filter, planner와 NavFn 플러그인, 위에서 지정한 v3 파일과 지형 제한층이 필요합니다. `--campus`는 [HTTP 순찰과 비용지도 갱신 중단](../hn_gateway/test/campus_http_trial.py)을 시험하고, Nav2에서 금지층을 하나씩 누락한 경우도 확인합니다. 임시 빌드 경로에 `campus_trial.json`, `no_keepout.json`, `no_terrain.json`과 로그가 남습니다.
- `--campus --serve`는 [캠퍼스 SIM 관제](http://127.0.0.1:8797/)를 시작합니다. 직접 조작할 때는 자동 시험의 갱신 중단 기능을 끕니다. 각 관제는 독립적으로 실행하며 Ctrl+C로 종료합니다.
- [기준 커밋 44c6847](https://github.com/HyperNova26/hypernova-robot/tree/44c6847207db06d232d8eee19bccab473123f815)의 인터페이스·상태 판정기·SimNav·Nav2 설정을 임시 디렉터리에 풉니다. Git 객체가 없으면 먼저 `git fetch origin main`으로 받습니다. 현재 브랜치와 작업 파일을 전환하지 않습니다.
- `--physics`는 MuJoCo 3.12.0과 [M3과 같은 정책 내보내기 환경](../hn_device_protocol/README.md)을 추가로 사용합니다. PyTorch 환경을 분리했다면 `HN_ACTOR_PYTHON`에 해당 실행 파일을 지정합니다. 학습이나 지도 생성을 실행하지 않습니다. 물리 시험용 합성 평지만 만듭니다.
- `--gait`는 M9 및 `--physics` 의존성, 연속된 로컬 도메인 세 개, `$HN_DATA_DIR/pair360_map_v3/src/PAIR360-Go2-mesh_v3/scene/`의 원본 XML과 두 지형 파일이 필요합니다. [입력 검사](test/gait_assets.py) 뒤 [시험 클라이언트](test/campus_gait.py)가 브라우저 없이 실행됩니다. `strict`·`patrol`·`stale`별로 `result.json`, `mission.json`, `assets.json`, `trace.npz`를 남깁니다.
- `--gait-stress`는 같은 실행 환경에서 `localization`·`crossing`·`library` 순으로 검증합니다. 한 건만 실행하려면 옵션 뒤에 해당 이름을 붙입니다. 장거리 시험은 임무 시작 후 시뮬레이션 시간으로 최대 20분입니다. [경로 대조](test/long_audit.py)는 승인 경로와 몸체 궤적, M1 추정 궤적과 임무 기록을 구분합니다.
- `--gait-repeat`는 같은 환경에서 전용 로컬 도메인 아홉 개를 차례로 사용합니다. `compound` 1회, `patrol` 5회, `library` 3회를 실행합니다. 개별 종류와 반복 횟수 지정, 저장 기록의 [독립 검사](test/repeat_audit.py)는 [M12 재현 절차](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)를 따릅니다.
- `--gait-robust`는 M12 환경에서 연속된 빈 로컬 도메인 아홉 개를 사용합니다. [M13 조건](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)을 하나만 지정하면 도메인 하나를 사용합니다. 도서관 왕복은 `library`를 지정해 별도로 실행합니다. 저장된 기록은 [독립 검사기](test/robustness_audit.py)로 확인합니다.
- `--gait-timing`은 전용 로컬 도메인 세 개에서 `delay20`, `delay120`, `combined13`을 순서대로 실행합니다. 도서관 왕복은 `--gait-timing library`로 따로 실행합니다. [M14 재현 절차](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)에 오프라인 접촉 분석과 시간 기록 검사 방법이 있습니다.
- `--gait-settle`은 도서관 왕복을 기본 2회 실행합니다. `--gait-settle combined13 10 2`처럼 조건, 대기 주기(5·10·25), 횟수(1~9)를 지정할 수 있습니다. [M15 재현 절차](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)와 [저장 기록 검사기](test/settle_audit.py)를 참고하세요.
- `--gait-turn`은 도서관 왕복 2회가 기본입니다. `--gait-turn combined13 2`처럼 단거리 조건과 반복 수(1~9)를 지정할 수 있습니다. [M16 재현 절차](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)를 참고하세요.
- `--gait-refine`은 M16의 네 가지 시험 조건과 반복 수를 그대로 받습니다. [M17 재현 절차](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)에 충돌 형상 대조와 상태 발행 중단 시험을 정리했습니다. [반복 검사기](test/refine_audit.py)가 전체 시도를 `refine.json`에 기록합니다.
- `--gait-fastdds delay20 2`는 [SIM 공통 설정](../../tools/fastdds_sim.sh)에서 발행 방식을 동기·비동기·비동기·동기 순서로 바꾸며 네 번 실행합니다. `delay20`, `combined13`, `delay120`, `library` 중 한 조건과 1~4쌍을 지정합니다. [M18 재현 절차](../../docs/architecture/patrol-scenarios.md#fast-dds와-제어-주기)와 [기록 검사기](test/fastdds_audit.py)를 참고하세요.
- `--gait-fresh`는 복합 조건 두 쌍이 기본입니다. M18의 네 조건 외에 `gap`은 순찰 상태 수신만 중단하고 `edge`는 명령을 읽은 뒤 적용하기 전에 허가를 만료시킵니다. [재현 절차](../../docs/architecture/patrol-scenarios.md#fast-dds와-제어-주기)와 [기록 검사기](test/freshness_audit.py)를 참고하세요.
- `--gait-queue`는 연속 순찰과 충전 정체를 각각 한 번 실행합니다. `complete`나 `stall` 하나와 반복 수 1~4를 지정할 수도 있습니다. [재현 절차](../../docs/architecture/patrol-execution.md#3-에너지-판단)와 [임무·충전 기록 검사기](test/queue_audit.py)를 참고하세요.
- `--m24 complete`는 캠퍼스 평면 SIM에서 두 임무와 사전 충전을 웹으로 실행합니다. `--m24 handoff`, `--m24 stall`, `--m24 --serve`는 각각 수동 인계, 충전 정체, 브라우저 조작용입니다. [M24 재현 절차](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)를 참고하세요.
- `--m25`는 전정대 자동 순찰, 횡단 장애물, 위치 상실, 스캔 만료와 점검 영상 누락을 시험합니다. 기본값은 로컬 ROS 도메인 5개를 순서대로 사용합니다. [인수 기준과 재현](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)을 참고하세요.
- [검증 스크립트](test/verify_sim.sh)는 임시 빌드 위치를 출력합니다. `patrol.json`에는 정상·중단 실행, 점검, 충전, 실제 수신한 명령과 측정 궤적을 담습니다. `tilt.json`, `collapse.json`은 독립된 고장 주입 기록입니다. 차단·목표 취소·정지 확인 시각을 구별합니다. `guard_exit.json`은 명령 발행기를 강제 종료한 뒤 수신기가 읽은 속도와 원본 허가 시각을 담습니다.
- `physics.json`의 `verdict`는 재생 결과이며 `m3_target_check`는 팀 한계 대조 결과입니다. 명령 재생과 계측에 성공해도 한계 위반이 있으면 정책 승인은 보류합니다. `hardware_approved`와 `navigation_approved`는 모두 거짓입니다.

## ROS 2 경계와 남은 검증

`HN_BUILD_M5=ON`일 때만 [guard_nav](../hn_motion_guard/src/guard_nav.cpp)를 빌드합니다.
[Nav2 연결](hn_patrol/ros_nav.py)은 승인한 구간만 5 cm 이하 간격으로 나누어 `FollowPath`로 전송합니다.
`controller_server`는 `/cmd_vel_nav`, `behavior_server`는 `/cmd_vel_recovery`를 사용합니다.
복구 출력은 격리하고 제어권·시각·발행자를 확인한 `hn_motion_guard`만 SimNav의 최종 `/cmd_vel`을 발행합니다.
[GuardedSimNav](hn_patrol/guarded_sim_nav.py)는 `/sim/m5/decision`의 실행 ID, 세대, 순번, 속도, 발급·만료 시각을 [수신 시와 사용 시](hn_patrol/velocity_lease.py)에 검사합니다.
원본 기한은 발급 후 최대 80 ms입니다. 같은 속도를 다시 받아도 기한이 늘어나지 않습니다. 이 검사는 한 호스트의 단조 시계를 전제로 합니다.
이동 허가를 회수한 뒤 취소 완료와 정지 확인을 기다립니다. 수동 전환 후에는 버튼 해제와 새 누름이 필요합니다.

M9는 캠퍼스의 3D 자료에서 만든 지형 제한층을 2D 비용지도에 반영합니다. M10~M20은 3D 보행을 시험하며 위치와 자세는 시뮬레이터에서 받습니다.
Nav2는 평면 프레임 `hn_nav_base`를 사용하고 M1과 LiDAR는 3D 몸체 프레임을 유지합니다. [장거리 기록 재생](../../docs/architecture/patrol-scenarios.md#기능별-시험-선택)도 가능합니다.
실내외 현장 이동, 점군 기반 위치 추정, 실제 카메라 판정과 재학습 정책의 전체 폐루프 주행은 아직 검증하지 않았습니다.
기존 4999의 목표가 [M3 한계 v0.1](../../docs/architecture/hyper-joint-limits.md)을 벗어납니다. AI팀 재학습 후 같은 시험을 반복하고 SW팀이 대조합니다.
[실물 구동 조건](../../docs/architecture/patrol-acceptance.md)은 별도로 유지합니다.
