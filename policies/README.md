# Policies

로봇의 학습 기반 policy를 만들고 검증하는 코드와 설정을 둡니다.

## 포함하는 것

- 학습·평가·export 코드
- 재현 가능한 hyperparameter와 환경 설정
- 관측, 행동, reward와 종료 조건 정의
- 평가 시나리오와 기준 결과 요약
- 외부 dataset·checkpoint의 출처, 버전과 checksum

ROS 2 inference node와 배포용 wrapper는 [`ros_pkgs/`](../ros_pkgs/)에 두고, 학습·평가용 scene은 [`sim_scenes/`](../sim_scenes/)에 있는 걸 씁니다.

dataset, checkpoint, model weight, 실행 log는 여기에 커밋하지 않습니다. 외부 Git 저장소를 통째로 써야 할 때만 submodule로 commit을 고정하고, 나머지는 어디에 있고 어떻게 재현하는지만 적어 둡니다.

## SIM 정책 교체

[M21 실행 절차](../docs/architecture/m21-policy.md)에서 모델을 변경할 때 필요한 시험을 확인할 수 있습니다.
[모델 등록](./hn_policy/catalog.py)은 기체·센서 명세와 가중치를 대조하고 [실행 세션](./hn_policy/session.py)은 원래 이동 허가와 새 관측을 검사합니다.
HYPER v1에서 Go2 대체 기체의 정책을 직접 사용할 수 없습니다. 모델이 낸 목표를 그대로 승인하거나 실물에 보내는 기능은 제공하지 않습니다.

## HYPER 관절 한계 인계

- [적용 명세와 선정 근거](../docs/architecture/hyper-joint-limits.md)
- [M3 기준 v0.1](hyper/joint_limits_v0.1.json), [검토용 표](hyper/joint_limits_v0.1.csv)
- [v0.2 학습 후보](hyper/joint_limits_v0.2_sim.json), [PyTorch 모듈](hyper/joint_limits_torch.py), [Go2 비교·검증 결과와 적용 예시](../docs/architecture/hyper-joint-limits-v0.2.md)

PyTorch 모듈의 기본값은 v0.1입니다. 비교할 때만 `profile_path`로 v0.2를 지정합니다. 재학습과 실기 승인은 아직 진행하지 않았습니다.
