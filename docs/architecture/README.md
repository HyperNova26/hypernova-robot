# 아키텍처

2026-12-31 · **HYPER v1 한 대의 캠퍼스 순찰** · 시스템 SW 설계 제안 v2

## 문서 안내

- [HYPER v1 한 대의 캠퍼스 순찰 시스템](./single-robot-patrol.md) — Jetson의 네 프로세스, 이동 권한, ROS 2 호환 기준과 실행 환경
- [장치 연동과 비상정지](./device-integration.md) — `hn_device`, CAN FD 계약, 보드별 차이, MCU 독립 감시와 차단 확인
- [임무 큐와 충전·복구 규칙](./patrol-execution.md) — 예약, 충전 우선순위, 보류와 재개
- [개발 순서와 인수 조건](./patrol-acceptance.md) — M1~M11 산출물, F01~F20의 구현 순서와 회귀 시험
- [M7 시뮬레이션 회귀 시험](./m7-simulation.md) — M1~M6 점검에서 재현한 11개 결함과 수정 후 판정
- [M8 웹 관제와 Nav2](./m8-web-nav2.md) — 임무 등록부터 자동 순찰, 단절 시 정지와 실행별 결과 확인까지
- [M9 캠퍼스 v3와 Nav2](./m9-campus-nav2.md) — 두 금지층을 포함한 캠퍼스 웹 순찰, 비용지도 감시와 정지 확인
- [M10 캠퍼스 3D 보행과 Nav2](./m10-campus-gait.md) — MuJoCo 관절 보행 피드백, 원본 정책 차단과 보정 비교, 고장 후 정지
- [M11 장거리 보행과 장애 대응](./m11-campus-stress.md) — 도서관 왕복, 이동 장애물 횡단, 위치 추정 불일치와 보류
- [HyperNova SW 아키텍처 이해하기](./software-architecture-overview.md) — SW팀의
  역할, 주요 데이터 경계와 정상·고장 시나리오를 설명하는 입문 문서
- [관절 운용 한계](./hyper-joint-limits.md) — M3 차단 기준 v0.1과 실기 확인 항목
- [관절 한계 v0.2 시뮬레이션 후보](./hyper-joint-limits-v0.2.md) — Go2 비교, HYPER 간섭·보행 시험과 학습 적용 방법

## 개발 흐름

~~~mermaid
flowchart TD
    A["M1 · 상태 모델과 안전 판정"] --> B["M2 · Jetson–STM32 계약"]
    B --> C["M3 · 가상 MCU와 장애 시험"]
    C --> D["M4 · BENCH 한 다리 관측"]
    C --> E["M5 · MOCK·SIM 순찰 통합"]
    D --> F["M6 · 독립 차단 시험부터 12축 REAL까지"]
    E --> F
    E --> G["M7 · M1~M6 결함 수정과 모의 재검증"]
    F -. 모의 시험 결과 .-> G
    G --> H["M8 · 웹 관제와 ROS 2 Nav2 연결"]
    H --> I["M9 · 캠퍼스 v3 순찰과 비용지도 감시"]
    I --> J["M10 · 캠퍼스 3D 지형과 MuJoCo 보행 폐루프"]
    J --> K["M11 · 장거리 보행, 횡단 장애물과 위치 오차"]
~~~

M4와 M5는 병행한다. M6에서 두 경로의 결과를 대조하고 [실물 안전 지침](../operations/safety.md)에 따라 단계적으로 시험한다.
문서의 시험 조건은 앞으로 검증할 기준이다. 보드 판본, 통신 수치, 실기 한계는 해당 구성의 시험 기록과 함께 확정한다.

## 기본 원칙

1. 팀 조직도가 아니라 시스템 경계로 모듈을 나눕니다.
2. 인터페이스와 단위, 좌표계, 시간 기준은 구현보다 먼저 정합니다.
3. 재사용 가능한 core 로직과 ROS 2·하드웨어 adapter를 분리합니다.
4. 안전은 기능 하나가 아니라 모든 계층이 지켜야 하는 조건입니다.

구체적인 선택은 [`docs/decisions/`](../decisions/)에 ADR로 남깁니다.
