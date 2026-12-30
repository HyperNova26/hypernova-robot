# ROS packages

온보드 로봇 소프트웨어와 운영자용 관제 소프트웨어를 기능별 ROS 2 package로 둡니다.

## 시뮬레이션 상태 감시

2026-12-30 기준 [hn_motion_guard](./hn_motion_guard/README.md)는 ROS 2 Jazzy에서 HYPER v1 한 대의 상태를 읽고 정지와 이동 조건을 판정합니다.
M1은 진단 전용입니다. 기준 인터페이스가 이 브랜치에 없는 경우에도 패키지의 검증 스크립트가 고정한 Git 커밋에서 임시로 빌드합니다.

## Jetson–STM32 통신 시험

[hn_device_protocol](./hn_device_protocol/README.md)은 M2의 12축 명령·관측 변환과 두 보드의 시험 구성을 검증합니다.
[IF-12 공통 코덱](../firmware/hn_link/README.md)을 사용하고 MuJoCo 보행 기록을 재생합니다. CAN 소켓과 ROS 노드를 열지 않습니다.

## 예상 기능 경계

아래는 초기 기능 분류입니다. M1과 M2에서 구현한 범위는 각 패키지 문서에서 확인할 수 있습니다.

- `interfaces`: message, service, action과 외부 protocol
- `bringup`: 기체·센서 구성별 통합 실행
- `locomotion`: 이동 제어와 state estimation
- `localization` / `navigation`: 지도, 위치 추정, 경로와 임무 실행
- `perception`: camera·LiDAR 처리
- `monitoring`: 진단, 기록, 상태 전달
- `operator`: 관제 UI와 원격 개입

## 기본 규칙

- package가 쓰는 `config/`, `launch/`, `test/`는 그 package 안에 둡니다.
- 기체 형상과 frame·joint는 [`description/`](../description/)이 기준본입니다. 복제하지 마세요.
- 재사용 가능한 core 알고리즘과 ROS 2·하드웨어 adapter를 분리합니다.
- 좌표계, 단위, timestamp, QoS, timeout은 인터페이스 문서에 적습니다.
- 외부 의존성은 복사하지 말고 package manager나 `.repos`, submodule로 버전을 고정합니다.
