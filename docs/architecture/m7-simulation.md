<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M7 · 순찰 SW 결함 11건의 시뮬레이션 회귀 시험

2026-12-31 · HYPER v1 한 대 · 점검 기준 `597d7c7` · 인터페이스 `44c6847` · ROS 2 Jazzy · MuJoCo 3.12.0

**M1~M6 점검에서 재현한 11건은 수정 후 회귀 시험을 통과했다. 실물 구동 승인은 계속 보류한다.**
이 시험은 명령을 언제 차단하고 어떤 근거로 큐와 기록을 갱신하는지 확인한다.
실물 CAN, MCU, 모터와 충전기는 연결하지 않았다. [M6 실물 인수 조건](./patrol-acceptance.md)은 유지한다.

## 결함별 재현 조건과 판정

| 번호 | 재현 조건 | 수정 후 확인한 동작과 시험 |
| ---: | --- | --- |
| 1 | 첫 이동 전에 앱 응답이 1.5초 만료된 뒤 같은 세대로 다시 누름 | [제어권](../../ros_pkgs/hn_device/test/test_authority.cpp)을 회수하고 속도 0 유지. 이미 받은 임무 허가·속도 후보도 만료 전에만 유효하다. 수동 재시작에는 정지 확인, 새 세대, 버튼 해제 후 누름이 필요하다. |
| 2 | 정상 상태 코드에서 축 피드백의 유효 비트만 지움 | [12축 각각](../../ros_pkgs/hn_device_protocol/test/test_telemetry.cpp)의 명시적 무효를 분할 수신과 구별한다. 가상 MCU의 FL hip 한 표본 무효로 즉시 철회하고 STOP 후 320 ms 동안 관절 명령이 나오지 않았다. |
| 3 | 0.45 m/s 주행 중 최종 발행기 강제 종료와 시뮬레이션 시계 정지 | [수신기](../../ros_pkgs/hn_patrol/hn_patrol/guarded_sim_nav.py)는 원본 만료를 매번 대조한다. [지연·재전송](../../ros_pkgs/hn_patrol/test/test_velocity_lease.py)으로 기한을 늘릴 수 없고 발급 후 최대 80 ms에 만료된다. |
| 4 | TRACKING 상태에서 LiDAR만 10 m 이동, 방향 오차 또는 시각 차이 주입 | [장착 변환까지 합성](../../ros_pkgs/hn_motion_guard/test/test_sim_ros.py)한 동일 시각 자세가 다르면 차단한다. 새 쌍이 300 ms 동안 없으면 별도로 보고한다. 입력이 복구돼도 보류를 유지한다. |
| 5 | 저잔량으로 제동하는 중 장애물 발생 | [충전 복귀와 재합류](../../ros_pkgs/hn_patrol/test/test_engine.py) 모두 장애물 해소 전 신규 목표와 이동 명령이 없었다. 3초 이상 막히면 보류한다. |
| 6 | 가상 비상정지 뒤 다른 고장 주입·해소, 관제 재기동, 재개 시도 | [MOCK 비상정지](../../ros_pkgs/hn_patrol/hn_patrol/sim.py)는 같은 DB에서 유지한다. 다른 고장 해소와 안정 정지 후 별도 해제가 필요하다. 해제만으로 임무를 재개하지 않는다. |
| 7 | 캠퍼스 지도에서 지형 금지층 또는 비용지도 반영 누락 | [지도 검사](../../ros_pkgs/hn_patrol/hn_patrol/route.py)가 DB를 열기 전에 거부한다. 기준 PGM에서 0은 차단하고 205는 기존 판정을 보존한다. |
| 8 | 실행 A의 화면 티켓으로 ID와 판본을 생략하고 실행 B 취소 시도 | [게이트웨이](../../ros_pkgs/hn_gateway/test/test_gateway.py)가 누락·불일치를 거절한다. 운용 정지는 즉시 처리하고 재전송은 중복 적용하지 않는다. |
| 9 | 새 관측 없이 같은 목표의 점검 결과가 60초 뒤 도착 | [수신 시](../../ros_pkgs/hn_patrol/hn_patrol/engine.py) 10초 기한, 촬영 시각, 위치와 정지 관측의 유효성을 재검사한다. 거부 사건과 미확인 결과를 남기고 다음 지점으로 넘어가지 않았다. |
| 10 | 목표 잔량 도달 뒤 5.5초 동안 계속 충전 | [충전 기록](../../ros_pkgs/hn_patrol/test/test_engine.py)에 종료 요청만 남기고 종료·분리 시각은 비워 뒀다. 종료 확인 후 전류가 다시 관측되면 종료 시각을 무효화한다. |
| 11 | R7 모의 인계에서 MCU 부팅 ID가 없거나 승인 중 변경됨 | [재기동 대조](../../tools/m6_sim/test_handoff.py)부터 명시적 재개까지 같은 새 ID를 요구한다. 누락·변경 시 이전 승인을 폐기하고 W2 목표를 내지 않는다. |

## 검증 결과

| 구간 | 결과 |
| --- | --- |
| M1·M2 | M1 모델 17건, ROS 2 4건, SimNav 전이와 MuJoCo 정상·갱신 중단·주저앉음 통과. M2 38건, Cortex-M4 오브젝트 컴파일, PCBA·R7 각각 200스텝과 1,800프레임 통과 |
| M3·M4 | M3 단위 35건, 최종 그래프 24/24. M4 단위 16건, 가상 수신 시험 16/16, MCU 방향 송신 0건 |
| M5 | pytest 139건 통과. 합성 평면에서 Nav2 사전 충전, W1·W2 점검과 귀환, 수동 전환·재개, 세 가지 고장 보류와 발행기 종료 확인 |
| 캠퍼스 비용지도 | Nav2 전역 비용지도에서 기존 금지 칸 2,264,296개 대조. 합성 지형 1칸에 비용 100이 반영되면 허용하고, 같은 칸이 0으로 남으면 기동 거부. 두 경우 모두 최종 속도 발행자 0개 |
| M6 | pytest 98건 통과. 전원 15건·축 70건·인계 37건·정지 7건·ROS 2 4건의 기대 판정 133/133 일치. 의도한 거부와 정지 미확인 포함 |

M3 첫 전체 실행은 23/24였다. 앱 응답 중단 시험에서 예상보다 일찍 정지한 원인은 첫 기록만으로 확정하지 못했다.
판정 시간을 유지하고 원본 시한 검사를 추가했다. 실패 시 최근 100주기의 입력·판정·노드별 시각을 저장한다.
이후 앱 만료 단독 시험 3회와 새 빌드의 전체 24건이 통과했다. 각 단계의 시험에는 중복이 있어 합계를 내지 않는다.

발행기 종료 시험에서 0이 아닌 마지막 수신 명령은 발급 후 79.79 ms에 관찰됐다. 만료 이후 235개 표본은 모두 0이었다.
이는 한 실행의 수신기 측정값이다. 실제 기계가 멈출 때까지의 시간과 거리는 확인하지 않았다.

## 재현 방법

[장치 시험](../../ros_pkgs/hn_device/README.md), [순찰 시험](../../ros_pkgs/hn_patrol/README.md), [인계 시험](../../tools/m6_sim/README.md)의 의존성을 준비한다.
저장소 루트에서 실물 브리지와 격리된 전용 로컬 도메인으로 순서대로 실행한다. 각 스크립트가 임시 결과 경로를 출력한다.

~~~bash
ROS_DOMAIN_ID=23 bash ros_pkgs/hn_motion_guard/test/verify_sim.sh --physics
bash ros_pkgs/hn_device_protocol/test/verify_sim.sh --physics
ROS_DOMAIN_ID=60 bash ros_pkgs/hn_device/test/verify_sim.sh --physics
ROS_DOMAIN_ID=38 bash ros_pkgs/hn_device/test/verify_sim.sh --bench --physics
ROS_DOMAIN_ID=91 bash ros_pkgs/hn_patrol/test/verify_sim.sh --physics
ROS_DOMAIN_ID=12 bash ros_pkgs/hn_patrol/test/verify_campus.sh
ROS_DOMAIN_ID=96 bash tools/m6_sim/verify_sim.sh --full
~~~

[캠퍼스 시험](../../ros_pkgs/hn_patrol/test/campus_nav2.py)은 `~/hypernova-data/nav2_v3`의 지도와 keepout을 읽고 임시 지형층에만 (21.9, 184.4) m 한 칸을 추가한다.
지도는 `77df714`의 완성본이며 출처는 PAIR360 (Kim et al., IEEE RA-L 2024, ODbL 1.0)과 팀 촬영본(2026-11-15)이다.
실제 3D 지형 주행과 주행 중 비용지도 갱신 감시는 별도 시험이 필요하다.

## 실물 구동 전 남은 조건

- 정책 4999는 M3에서 여섯 번째 목표가 차단됐다. M5 속도 재생에서도 1,044스텝 중 892스텝이 v0.1을 벗어났다. 재학습은 AI팀에서 진행하며 SW팀의 [운용 한계](./hyper-joint-limits.md)는 유지했다.
- M6에서 속도 0을 요청한 뒤 5초 안에 몸체와 12축의 동시 안정 정지를 확인하지 못했다. 전진·회전과 독립 전원 차단에 대한 실물 증거가 필요하다.
- 별도 검토 가설인 IF-12 적용 응답과 실제 송신 순번의 일치 여부는 이번 11건과 구분한다. 중간 순번을 건너뛴 실제 그래프 시험이 남아 있다.
