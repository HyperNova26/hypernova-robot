# ROS packages

온보드 로봇 소프트웨어와 운영자용 관제 소프트웨어를 기능별 ROS 2 package로 둡니다. ROS 2 배포판과 workspace 구성은 첫 실행 베이스라인을 만들면서 정합니다.

## 예상 기능 경계

후보만 적어 둡니다. package를 만들거나 책임 범위를 정한 단계는 아닙니다.

- `interfaces`: message, service, action과 외부 protocol. 첫 package로 [`hn_interfaces`](hn_interfaces/)를 만들었습니다(2026-11-18, `LocomotionStatus`와 S-005의 `LocalizationStatus`. 2026-11-19에 시뮬레이터 고장 주입 서비스 `InjectFault` 추가). SW 모듈과 관제 앱용 정의(2026-11-22 초안, 처음에는 `hn_sw_msgs`)도 2026-12-17에 이 package로 합쳤습니다([ADR-0007](../docs/decisions/0007-merge-sw-interfaces.md) Proposed).
- `bringup`: 기체·센서 구성별 통합 실행
- `locomotion`: 이동 제어와 state estimation
- `localization` / `navigation`: 지도, 위치 추정, 경로와 임무 실행. 시뮬레이터와 Nav2를 잇는 [`hn_nav2_sim`](hn_nav2_sim/)을 만들었습니다(2026-11-30, G-009). 실기 Super-LIO 출력을 Nav2 계약(/odom, odom→trunk, pair360_map→odom)으로 잇는 [`hn_lio_bridge`](hn_lio_bridge/) 실험 package(2026-12-17, `ai/nav2-experiments`)
- `perception`: camera·LiDAR 처리. 실기 LiDAR에서 지면을 걸러 `/lidar/obstacle_points`를 내는 [`hn_ground_seg`](hn_ground_seg/) 실험 package(2026-12-17, `ai/nav2-experiments`)
- `monitoring`: 진단, 기록, 상태 전달
- `operator`: 관제 UI와 원격 개입

## 기본 규칙

- package가 쓰는 `config/`, `launch/`, `test/`는 그 package 안에 둡니다.
- 기체 형상과 frame·joint는 [`description/`](../description/)이 기준본입니다. 복제하지 마세요.
- 재사용 가능한 core 알고리즘과 ROS 2·하드웨어 adapter를 분리합니다.
- 좌표계, 단위, timestamp, QoS, timeout은 인터페이스 문서에 적습니다.
- 외부 의존성은 복사하지 말고 package manager나 `.repos`, submodule로 버전을 고정합니다.
