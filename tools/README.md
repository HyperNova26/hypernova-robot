# Tools

여러 사람이 반복해서 쓰는 개발·검증·변환 도구를 둡니다.

도구에는 이 정도를 같이 적습니다.

- 목적과 입력·출력
- 필요한 환경과 의존성 버전
- 사용 예시와 실패했을 때 되돌리는 방법

개인 경로가 박힌 일회성 script, 비밀정보, 생성된 binary는 넣지 마세요. 특정 패키지에서만 쓰는 도구는 그 패키지 가까이에 두고, 여러 영역에서 같이 쓰게 되면 그때 이 디렉터리로 올립니다.

## 단일 기체 SIM 검사

저장소 루트에서 `python3 -B tools/verify_sim.py`로 합성 임무·계층·수신 설정·웹 시험을 실행합니다.
MuJoCo와 `HN_DATA_DIR`(기본 `~/hypernova-data`)의 캠퍼스 v3 지도·금지층·지형 제외층이 있으면
[두 기본 경로의 위치 추정과 정지 구역 검사](m48_sim/test_campus_position.py)도 수행합니다. 입력이 없으면 이 검사만 건너뜁니다.
이 검사는 거리 센서와 주행거리계 모의 입력을 사용합니다. 12축 전체 경로는 `bash ros_pkgs/hn_patrol/test/verify_sim.sh --route12`로 따로 판정합니다.
`--full --check`로 통합 환경을 먼저 확인하고 `--full`로 CPU 에뮬레이션, 위치 복구, 12축 순찰과 수신 진단을 연결합니다.
[인수인계 안내](../docs/architecture/m44-handoff.md)에 의존성, 실행 결과와 개별 재현 방법을 정리했습니다.

## HYPER 관절 한계 검사

`python3 tools/check_hyper_joint_limits.py`로 설정·좌우 대칭·작업공간을 검사합니다.
Python 3.10 이상이 필요합니다. 정적 충돌 검사는 [v0.1](../docs/architecture/hyper-joint-limits.md#7-재현-방법)에서
MuJoCo 3.3.7과 원본 MJCF를, v0.2에서 MuJoCo 3.12.0과 HYPER v1 URDF를 사용합니다.

`tools/simulate_joint_limits.py`는 정책 4999를 합성 평지에서 실행하고 판본별 속도·보정량·충돌·토크를 비교합니다.
준비 방법과 PyTorch 단위 시험은 [v0.2 재현 절차](../docs/architecture/hyper-joint-limits-v0.2.md#재현)에 있습니다.

## M6 실물 구동 전 모의 시험

`bash tools/m6_sim/verify_sim.sh`로 모의 부하, 축별 IF-12 피드백, 정지 판정과 수동 충전 인계를 검사합니다.
`--full`을 붙이면 ROS 2 가상 MCU와 MuJoCo 정책 4999 재생도 실행합니다.
[필요한 환경과 시험 결과](./m6_sim/README.md)에서 회귀 시험의 일치 여부와 실물 인수 보류 사유를 확인할 수 있습니다.
