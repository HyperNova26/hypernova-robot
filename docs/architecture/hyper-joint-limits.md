<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HYPER 관절 운용 한계 v0.1 — SW팀 기준과 AI팀 적용 명세

> 2026-12-30 추가 검토 · [v0.2 학습 후보와 정책 4999 폐루프 비교](./hyper-joint-limits-v0.2.md)를 별도로 기록했다.
> M3의 차단 기준과 아래 정적 시험 기록은 v0.1을 유지한다. 검증 JSON의 도구 해시는 최초 시험 당시 판본이다.

- 작성일: 2026-11-10, 작성: HYPERNOVA Project Team 및 기여자
- 대상: HYPER v1, 원본 commit `e5f9ed59ce04bc668f6830da51bafec7e75aef74`
- 상태: **학습용 설계 기준. 정적 형상 샘플링 검토 완료. 실기 승인값 아님.**
- 범위: 관절 목표각 범위, 실제 관절각에 적용할 soft 경계, 조합 제약과 적용 명세.
- 수행하지 않은 것: 학습, 학습 성능 평가, 동적 시뮬레이션, 실기 시험.

## 운용 한계 결정과 변경

**SW팀이 기체별 관절 운용 한계를 정하고 변경을 승인한다.** SW팀은 기구·전장 담당자가 확인한
간섭, 구동기 특성, 보정값과 시험 결과를 근거로 적용 범위와 판본을 관리한다.
AI팀은 전달받은 기준에 맞춰 보행 정책을 학습·평가하고, 추가로 필요한 동작과 그 근거를 SW팀에 전달한다.

현재 v0.1은 평지 저속 보행 학습과 M3 차단 시험에 사용하는 설계안이다. 실기 운용 한계는 미확정이다.
정책이 한계를 초과하면 SW팀이 좌표·부호·영점과 한계의 선정 근거부터 대조한다.
한계를 변경할 때는 근거와 검증 결과를 새 판본에 기록한다. 기존 시험 결과에는 당시 판본을 유지한다.

## 전달 파일

| 파일 | 용도 |
| --- | --- |
| [joint_limits_v0.1.json](../../policies/hyper/joint_limits_v0.1.json) | 단일 기준 설정. 단위·관절 이름·제약·미확인 항목 포함 |
| [joint_limits_v0.1.csv](../../policies/hyper/joint_limits_v0.1.csv) | 12개 관절 검토용 표. JSON과 같은 값 |
| [joint_limits_sources.json](../../policies/hyper/joint_limits_sources.json) | 원본 버전과 파일별 Git blob 해시 |
| [정적 검사](#7-재현-방법) | 실행 시 검사 요약과 설정·검사 도구 해시를 로컬에 생성한다. |
| [검사 도구](../../tools/check_hyper_joint_limits.py) | 설정·운동학·조합 자세 검사를 재현하는 도구 |

이번 파일은 로컬 인계 산출물이다. 외부 HYPER 저장소의 URDF, USD, 학습 코드와 기존 정책은 변경하지 않았다. 외부 코드·mesh·정책 가중치는 이 저장소에 복사하지 않았다.

## 1. 채택 값

모든 각도는 **관절 출력축 기준 rad**다. base는 x 전방, y 왼쪽, z 위다. hip 축은 +x, thigh·calf 축은 +y이며, 관절각 0에서 다리가 아래로 뻗는다. 좌우 미러링에서는 hip 부호만 반전한다.

| 관절 | 기준 자세 | 목표각 명령 범위 | 학습 soft 경계 |
| --- | ---: | --- | --- |
| FL_hip_joint | +0.10 | −0.15 ~ +0.30 | −0.10 ~ +0.25 |
| FR_hip_joint | −0.10 | −0.30 ~ +0.15 | −0.25 ~ +0.10 |
| RL_hip_joint | +0.10 | −0.15 ~ +0.30 | −0.10 ~ +0.25 |
| RR_hip_joint | −0.10 | −0.30 ~ +0.15 | −0.25 ~ +0.10 |
| FL_thigh_joint | +0.80 | +0.25 ~ +1.20 | +0.30 ~ +1.15 |
| FR_thigh_joint | +0.80 | +0.25 ~ +1.20 | +0.30 ~ +1.15 |
| RL_thigh_joint | +1.00 | +0.30 ~ +1.40 | +0.32 ~ +1.30 |
| RR_thigh_joint | +1.00 | +0.30 ~ +1.40 | +0.32 ~ +1.30 |
| FL_calf_joint | −1.50 | −2.10 ~ −0.90 | −2.00 ~ −1.00 |
| FR_calf_joint | −1.50 | −2.10 ~ −0.90 | −2.00 ~ −1.00 |
| RL_calf_joint | −1.50 | −2.10 ~ −0.90 | −2.00 ~ −1.00 |
| RR_calf_joint | −1.50 | −2.10 ~ −0.90 | −2.00 ~ −1.00 |

**앞다리는 표만 적용하면 안 된다.** 다음 두 관절 조합 제약을 함께 적용한다.

```text
outward_hip = q_hip       # FL
outward_hip = -q_hip      # FR

목표각: q_thigh + 1.65 × max(outward_hip, 0) ≤ 1.40
soft:   q_thigh + 1.65 × max(outward_hip, 0) ≤ 1.38
```

예를 들어 앞다리의 바깥쪽 hip 각도가 0.30이면 thigh 목표각 상한은 표의 1.20이 아니라 **0.905 rad**다. 왼쪽과 오른쪽은 바깥쪽 각도로 환산한 뒤 같은 식을 적용한다. 이 계수는 HYPER 형상 검사로 선정한 공학적 경계이며, 다른 로봇에서 복사한 값이 아니다.

![앞다리 hip과 thigh의 운용 범위](../assets/hyper-joint-envelope-v0.1.png)

그림의 빨간 선은 calf를 −1.5 rad로 고정한 단면에서 검출한 첫 접촉이다. 전체 자세의 충돌 경계나 정확한 CAD 간섭 경계를 뜻하지 않는다. 초록 점은 아래에서 정의한 발 작업공간의 역기구학 결과다.

## 2. 레퍼런스에서 채택한 방식

| 레퍼런스 | 코드에서 확인한 사항 | 채택 판단 |
| --- | --- | --- |
| Isaac Lab 2.3.0 Go2 | 기본각 + action scale 0.25, explicit PD. 기본 `dof_pos_limits` 보상 가중치는 0이며 Go2 flat/rough에서도 변경하지 않음 | 현재 HYPER와 같은 계보. scale과 관절 명명 규칙을 유지하되, soft 경계는 실제 보상에 명시적으로 연결 |
| ETH legged_gym A1 | scale 0.25, soft factor 0.9, 관절 경계 초과 페널티 활성화 | 기구 범위와 학습 페널티를 분리하는 방식 참고 |
| ETH legged_gym ANYmal C | scale 0.5, 다른 앞뒤 기준 자세, actuator network 사용 | 로봇별 자세·구동 방식 차이를 확인. 해당 A1과 동일한 soft 페널티를 쓴다고 일반화하지 않음 |
| Unitree unitree_rl_lab Go2 | 경계 초과와 기준 자세 이탈을 별도로 페널티화하고 정지 시 자세 이탈 페널티 강화 | 정상 자세 유도와 경계 제한의 역할을 분리. 자세 보상 강도는 AI팀 담당 |

고정 출처:

- [Isaac Lab Go2 rough](https://github.com/isaac-sim/IsaacLab/blob/3c6e67bb5c7ada942a6d1884ab69338f57596f77/source/isaaclab_tasks/isaaclab_tasks/manager_based/locomotion/velocity/config/go2/rough_env_cfg.py), [기본 보상](https://github.com/isaac-sim/IsaacLab/blob/3c6e67bb5c7ada942a6d1884ab69338f57596f77/source/isaaclab_tasks/isaaclab_tasks/manager_based/locomotion/velocity/velocity_env_cfg.py)
- [A1](https://github.com/leggedrobotics/legged_gym/blob/8fa29acc6fd1910c3d9659eef6310bdd301cde0a/legged_gym/envs/a1/a1_config.py), [ANYmal C](https://github.com/leggedrobotics/legged_gym/blob/8fa29acc6fd1910c3d9659eef6310bdd301cde0a/legged_gym/envs/anymal_c/mixed_terrains/anymal_c_rough_config.py)
- [Unitree Go2 task](https://github.com/unitreerobotics/unitree_rl_lab/blob/4960b84732b0c2ec593dccbfe963fda1bcd7b1e3/source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/go2/velocity_env_cfg.py)

확인한 공개 코드들이 동일한 학습 제한을 사용하는 것은 아니다. HYPER의 실제 상속 버전을 기준으로 적용 위치를 확인했으며, 최신 main의 동작을 Isaac Lab 2.3.0의 동작으로 간주하지 않았다.

## 3. HYPER에서 값을 도출한 근거

### 3.1 형상과 기준 자세

URDF의 thigh 길이 0.2000 m, calf 길이 0.21646923884 m, hip 옆방향 오프셋 0.0958 m, 발 반지름 0.025 m를 사용했다. 기존 기본각은 정책 좌표 규약을 유지하기 위해 보존했다. 새로운 무게중심 최적화나 실기 영점 교정 결과라는 뜻은 아니다.

첫 작업공간은 평지 저속 보행용 **설계 선택**이다. 사용자 요구로 이미 확정된 성능이나 로봇의 최대 도달 범위가 아니다.

| 다리 | 앞뒤 x | 바깥쪽 y | 아래쪽 거리 |
| --- | --- | --- | --- |
| 앞다리 | −0.06 ~ +0.08 m | +0.10 ~ +0.15 m | 0.26 ~ 0.33 m |
| 뒷다리 | −0.09 ~ +0.08 m | +0.10 ~ +0.15 m | 0.26 ~ 0.33 m |

위 좌표는 **hip 외전축에서 발 중심까지**다. 몸체 중심 기준이 아니며, 오른쪽도 바깥쪽을 양수로 표시한다. 발이 평지에 닿는다면 이 아래쪽 거리는 hip 축의 지상 높이 약 0.285~0.355 m에 해당한다. 기존 spawn 높이 0.4 m를 정상 보행 높이로 취급하지 않았다.

각 다리에서 21 × 11 × 15 = 3,465개 위치를 계산했다. 단순 평면 IK가 아니라 hip 오프셋을 포함한 3자유도 역기구학을 사용하고, FK 및 MJCF 발 위치와 교차 확인했다.

| 관절 | 작업공간에서 계산된 각도 범위, 왼쪽/바깥쪽 기준 |
| --- | --- |
| hip | 약 0.0127 ~ 0.1984 rad |
| 앞 thigh | 약 0.3322 ~ 1.1440 rad |
| 뒤 thigh | 약 0.3322 ~ 1.2212 rad |
| calf | 약 −1.7853 ~ −1.0449 rad, 앞뒤 합친 범위 |

이 범위를 포함하면서 hip의 안쪽 이동, knee의 추가 굽힘, thigh의 자세 변화 여유를 둔 것이 채택 표다. 여유 폭은 초기 설계 선택으로 표시하며, 동적 복원 성능을 입증했다고 해석하지 않는다. 실제 학습 정책에 이 발 궤적을 강제하지 않는다.

### 3.2 조합 검사로 수정한 부분

- hip을 벌릴수록 앞 thigh의 몸체 간섭이 빨라진다. 단일 관절 검사에서 얻은 thigh 상한을 전체 hip 범위에 적용할 수 없어 선형 조합 제약을 추가했다.
- 앞 thigh 상한 1.30, 뒤 thigh 하한 0.10을 포함한 후보는 단일 다리 조합 검사에서 통과했지만, 네 다리 무작위 조합 30,000회에서 13회 침투가 검출됐다.
- 뒤 thigh 하한만 0.25로 올린 후보도 30,000회 중 1회 침투했다. 앞뒤 발과 calf가 가까워지는 조합이었다.
- 최종 앞 thigh 상한을 1.20, 뒤 thigh 하한을 0.30으로 정했다. 정의한 발 작업공간을 보존하면서 해당 조합을 배제한다.
- 앞다리 명령 조합식의 절편을 1.40으로 정해, 초기 절편 1.45 후보의 약 0.9 mm 근접 상태보다 거리를 확보했다. 이는 정적 mesh 검사상의 여유다.

후보 선정은 학습 결과에 의존하지 않았다. 제한을 좁혀 학습 성능이 좋아졌다고 주장하지 않는다.

## 4. 검증 결과와 적용 범위

MuJoCo 3.3.7에서 `mj_forward`만 호출했다. 시간 적분, 정책 실행, 학습은 수행하지 않았다. 원본 URDF·MJCF·충돌 mesh 38개 파일의 해시를 대조했다.

| 검사 | 평가 횟수 | 침투 검출 |
| --- | ---: | ---: |
| 선택한 발 작업공간의 IK 자세 | 13,860 | 0 |
| 다리별 3관절 조합 격자 | 51,300 | 0 |
| 모든 6개 다리 쌍의 조합 격자 | 93,750 | 0 |
| 전체 관절 상·하한 조합에 명령 제한 적용 | 4,096 | 0 |
| 네 다리 무작위 조합, seed 20261110 | 100,000 | 0 |
| 합계 | 263,006 | 0 |

횟수는 평가 호출 수다. projection 때문에 중복 자세가 포함될 수 있다. 침투 판정 허용오차는 1 μm이며, 5 mm 이내 근접 접촉도 조회했다. 검사 대상에서 보고된 최소 간격은 약 **2.267 mm**다. 선택한 발 작업공간에서는 약 **3.467 mm**였다. 이는 샘플의 결과이며 연속 영역 전체의 최소 간격 보증이 아니다.

검사기가 실제로 충돌을 찾는지도 확인했다. FL hip 0.30, thigh 1.20, calf −1.50의 알려진 불량 조합에서 약 6.47 mm 침투를 검출했다.

### 검증하지 못한 부분

검사는 원본 모델의 기본 충돌 필터를 사용하므로 인접 링크와 고정 결합 링크의 모든 간섭을 검증하지 않는다. 인접 링크를 별도 거리 조회하면 기준 자세부터 37개 형상 쌍이 겹친다. 축·풀리·조립부 및 볼록 껍질 근사의 영향을 포함하므로 이를 모두 실제 CAD 충돌이라고 판단할 수도, 무시해도 된다고 판단할 수도 없다.

원본 CAD 자료는 knee 약 −2.6529 rad에서의 간섭과 조립 자세의 기존 겹침을 보고한다. 이번 명령 하한 −2.10은 그 접힘 구간을 사용하지 않지만, 인접 링크 CAD 검증을 대체하지 않는다.

따라서 `physical_rad`는 **null**, `hardware_approved`는 **false**다. 이 필드를 원본 Go2 한계로 자동 채우지 않는다. 실제 관절은 명령 범위 안의 목표각을 받아도 관성·외력·지연 때문에 범위를 벗어날 수 있다. 이번 2.267 mm를 실기의 제동 거리나 제작 공차 여유로 사용하면 안 된다.

## 5. AI팀 적용 명세

### 5.1 목표각 경로

```text
raw_action
  → q_nominal + 0.25 × raw_action
  → 관절별 command_rad로 목표각 제한
  → 앞다리 hip/thigh 조합 제한
  → PD 및 기존 구동기 모델
```

관절 이름으로 매핑한다. 원본 deploy.json은 hip 4개 → thigh 4개 → calf 4개 순서이고, MuJoCo는 다리별 hip → thigh → calf 순서다. 설정 JSON의 나열 순서를 시뮬레이터 관절 순서로 사용하지 않는다.

Isaac Lab 2.3.0의 `JointPositionActionCfg.clip`은 scale과 offset을 적용한 **후의 목표각**에 작용한다. 따라서 `{joint_name: tuple(command_rad)}`를 전달하는 방식으로 표의 절대각 범위를 적용한다. 앞다리 조합 제한은 이 처리 뒤에 추가한다. [action 처리 코드](https://github.com/isaac-sim/IsaacLab/blob/3c6e67bb5c7ada942a6d1884ab69338f57596f77/source/isaaclab/isaaclab/envs/mdp/actions/joint_actions.py)

조합 제한에서는 먼저 잘린 hip 목표각으로 상한을 계산하고 thigh 목표각만 내린다. 실행 순서는 바꾸지 않는다. 초기화·reset의 실제 관절 상태도 명령·조합 범위를 만족하도록 구성한다. 실제 `q`를 매 스텝 강제로 잘라내는 구현은 사용하지 않는다.

### 5.2 soft 경계의 적용

페널티는 목표각이 아니라 **실제 관절각**에서 계산한다.

```text
P_joint = Σ [max(soft_lower − q, 0) + max(q − soft_upper, 0)]
P_front = Σ_front max(q_thigh + 1.65 × max(outward_q_hip, 0) − 1.38, 0)
reward contribution = −w_joint × P_joint − w_front × P_front
```

AI팀은 두 가중치를 명시적으로 활성화해야 한다. 가중치 수치와 기준 자세 이탈 보상의 강도는 AI팀 튜닝 범위다. 이번 파일은 값이 전달됐다는 이유로 기존 가중치 0이 바뀐다고 가정하지 않는다.

권장 연결 방식은 이 JSON을 읽는 별도 reward term이다. 기존 `joint_pos_limits` reward는 asset의 `soft_joint_pos_limits`를 읽으므로 JSON을 파일로 두기만 해서는 새 경계를 사용하지 않는다. 기본 `soft_joint_pos_limit_factor=0.9`로 계산된 경계와 이번 explicit 경계를 혼용하거나, 이번 값에 다시 0.9를 곱하지 않는다.

### 5.3 학습·배포 일치

현재 HYPER deploy controller는 `joint_pos_limits`에 목표각을 clip하지만, 학습 action 설정에는 같은 좁은 clip이 없다. 새 정책에는 위 목표각 처리와 조합 제약을 **학습·평가·export·배포에 동일하게** 적용해야 한다.

원본 deploy.json의 `joint_pos_limits`는 Go2에서 가져온 물리 모델 한계다. 새 명령 범위를 이 필드에 덮어써 물리 한계와 혼동하지 말고, 별도 `command_rad`와 조합 제약으로 처리한다. 명령 범위를 URDF의 실제 기계 스토퍼로 자동 변환하지 않는다.

기존 정책의 `last_action`은 raw action이다. 목표각 clipping 후의 action으로 관측 의미를 바꾸지 않는다. 바꾸려면 AI팀이 학습과 배포를 함께 변경해야 한다. 기존 체크포인트에 이번 범위를 사후 적용한 결과는 새 명세를 따르는 학습 결과가 아니다.

자기충돌은 유지한다. 몸체-지면 종료와 자기접촉을 구분한 HYPER의 현재 처리도 함께 유지한다. 각도 범위를 제한했다고 실제 접촉 검사를 제거하지 않는다.

## 6. 구동 값과 남은 하드웨어 확인

최신 원본은 12개 모두 GO-M8010-6, 감속비 6.33, 무릎 벨트 1:1, 출력축 모델상 최대 23.7 N·m와 30 rad/s로 정의한다. 이전 대화에서의 ‘무릎 벨트비 미확인’과 Go2 calf의 45.43 N·m/15.7 rad/s는 이 버전의 기준이 아니다. [HYPER 구동기 정의](https://github.com/jaemin0319/HYPER/blob/e5f9ed59ce04bc668f6830da51bafec7e75aef74/isaaclab/hyper_lab/robots.py)

이번 인계에서는 현재 모델의 peak 한계와 토크-속도 곡선을 유지한다. 23.7 N·m를 연속 토크로 간주하지 않고, 최대 토크와 최대 속도를 동시에 낼 수 있다고 가정하지 않는다. 다음은 새 값을 꾸며 넣지 않고 미확인으로 남겼다.

- 실기 encoder 영점·방향·허용 오차, 스토퍼와 배선 범위.
- 인접 링크의 정확한 CAD 간섭, 조립부 기존 겹침.
- 연속 전류·열 한계와 벨트 허용 하중.
- 지연·추종 오차·제동 성능, 실기 목표각 변화속도 제한.
- 발 질량 0.5866 kg과 CAD 재질 지정의 적정성.

이 항목은 AI팀의 학습 가중치 튜닝으로 확정할 값이 아니다. 실제 기체에 적용하기 전에 기구·전장·제어 담당자가 확인한다.

## 7. 재현 방법

설정·운동학 검사에는 Python 표준 라이브러리만 필요하다. 저장소 루트에서 실행한다.

```bash
python3 tools/check_hyper_joint_limits.py
```

충돌 재현에는 Python 환경에 `mujoco==3.3.7`과 numpy를 설치하고, 별도 위치에 HYPER의 고정 commit을 준비한다. 필요한 파일은 sources manifest에 기록돼 있다. 외부 파일은 repo 안에 복사하지 않는다.

```bash
python3 tools/check_hyper_joint_limits.py \
  --collision \
  --source-root /absolute/path/to/HYPER-at-e5f9ed59 \
  --output /tmp/hyper-joint-limits-validation.json
```

명령은 기본적으로 파일을 수정하지 않는다. `--output`을 지정한 경우 결과 JSON만 쓴다. 입력 해시가 다르거나 설정·운동학 검사가 실패하면 중단하고, 충돌이 검출되면 결과를 저장한 뒤 실패 상태로 종료한다. 원상복구는 생성한 결과 파일을 지우면 된다.

## 8. 인계 완료 범위

SW팀의 산출물은 **수치가 있는 초기 운용 범위, 조합 제한, 선정 근거, 재현 가능한 정적 검사와 AI팀 적용 명세**다. 학습 실행, 보상 가중치 튜닝과 정책 성능 평가는 AI팀이 맡는다.

AI팀이 범위 확장을 요청할 때는 관절 이름, 필요한 동작, 해당 자세 또는 관절각 구간을 함께 전달한다. SW팀이 그 조건의 기구·작업공간 근거를 검토해 변경 여부를 결정한다. 이번 제한의 실기 승인 여부는 학습 성공 여부와 별도로 관리한다.

## 9. 펌웨어와 IF-12의 단위 변환

**12축의 SIM 관절 출력축 목표각을 아래와 같이 지정한다. 실물 모터의 절대 최솟값과 최댓값은 12축 모두 미확정이다.**
실기 보정 완료 축은 0개다. [인계 JSON](./m18-joint-ranges.json)의 각 축에서 `physical_joint_rad`, `absolute_rotor_rad`,
방향·영점·실효 감속비를 모두 `null`로 유지한다. 빈 값을 0, URDF 한계, 펌웨어 기본값으로 채워 구동을 허가하지 않는다.

### IF-12가 받는 값

위치는 [IF-12](../../firmware/hn_link/README.md)의 부호 있는 16비트 `q_mrad`다. 1 rad는 1,000 mrad다.
인계 범위는 양 끝값을 포함한다. 슬롯과 정책 인덱스는 모두 0부터 센다. 정책은 관절 종류별 순서, IF-12는 다리별 순서이므로 정확한 관절 이름으로 연결한다.
슬롯은 통신상 위치이며 버스 번호와 모터 ID는 별도로 확인한다.

| IF-12 슬롯 | 정책 인덱스 | 관절 이름 | 기준 자세 mrad | 명령 최소 mrad | 명령 최대 mrad | 관측 soft 구간 mrad | URDF 모델 구간 rad |
| ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 0 | 0 | FL_hip_joint | 100 | −150 | 300 | −100~250 | −1.0472~1.0472 |
| 1 | 4 | FL_thigh_joint | 800 | 250 | 1200 | 300~1150 | −1.5708~3.4907 |
| 2 | 8 | FL_calf_joint | −1500 | −2100 | −900 | −2000~−1000 | −2.7227~−0.83776 |
| 3 | 1 | FR_hip_joint | −100 | −300 | 150 | −250~100 | −1.0472~1.0472 |
| 4 | 5 | FR_thigh_joint | 800 | 250 | 1200 | 300~1150 | −1.5708~3.4907 |
| 5 | 9 | FR_calf_joint | −1500 | −2100 | −900 | −2000~−1000 | −2.7227~−0.83776 |
| 6 | 2 | RL_hip_joint | 100 | −150 | 300 | −100~250 | −1.0472~1.0472 |
| 7 | 6 | RL_thigh_joint | 1000 | 300 | 1400 | 320~1300 | −0.5236~4.5379 |
| 8 | 10 | RL_calf_joint | −1500 | −2100 | −900 | −2000~−1000 | −2.7227~−0.83776 |
| 9 | 3 | RR_hip_joint | −100 | −300 | 150 | −250~100 | −1.0472~1.0472 |
| 10 | 7 | RR_thigh_joint | 1000 | 300 | 1400 | 320~1300 | −0.5236~4.5379 |
| 11 | 11 | RR_calf_joint | −1500 | −2100 | −900 | −2000~−1000 | −2.7227~−0.83776 |

- SW팀의 [v0.1](../../policies/hyper/joint_limits_v0.1.json)은 평지·저속 설계 기준이다. [M3 빌드](../../ros_pkgs/hn_device/CMakeLists.txt)도 이 판본을 사용한다. [v0.2](./hyper-joint-limits-v0.2.md)는 별도 학습 비교 후보다.
- 명령 한계는 목표각에 적용한다. soft 구간은 시뮬레이터의 **관측각**에 학습 페널티를 적용할 때 사용한다. 목표를 제한해도 실제 추종 중 관측각이 이 구간을 벗어날 수 있다. 피드백을 잘라 이상을 숨기지 않는다.
- [고정 URDF](https://github.com/HyperNova26/hypernova-robot/blob/44c6847207db06d232d8eee19bccab473123f815/description/hn_v1_hyper/hypernova_hyper.urdf#L1-L12)는 CAD 기반 형상에 Go2의 관절 좌표와 위치 범위를 사용한다. 기체 기준 전방 +x, 왼쪽 +y, 위 +z이며 hip 회전축은 +x, thigh와 calf는 +y다. 기준 자세와 기계 영점은 구분한다.

### 앞다리에 추가로 적용할 조건

FL과 FR 각각에 대해 아래 식을 **개별 상하한과 동시에** 만족해야 한다. 단위는 mrad다. 정수 연산의 중간값은 부호 있는 32비트 이상을 사용한다.

```text
outward = max(0, hip)          # FL
outward = max(0, -hip)         # FR
20 × thigh + 33 × outward ≤ 28000     # 명령
20 × thigh + 33 × outward ≤ 27600     # 관측 soft
```

예를 들어 FL hip이 +300, FR hip이 −300이면 해당 앞다리 thigh의 명령 상한은 **905 mrad**다.
906 mrad부터 위반한다. 뒤쪽 두 다리에는 이 연동식을 적용하지 않는다.
12축 중 한 축이라도 누락·중복·초과되면 해당 명령 묶음 전체를 거부한다.
[오프라인 검사기](../../tools/m18_joint_ranges.py)는 이 위치 조건만 평가하며 실제 MCU에 설치되는 코드가 아니다.

#### 원안과 반올림 결과

[호스트 변환](../../ros_pkgs/hn_device_protocol/src/host.cpp)은 위치를 float32 rad로 받아 1,000을 곱하고 가장 가까운 정수로 반올림한다. 정확히 중간이면 0에서 멀어지는 쪽이다.

- FL `(hip, thigh) = (0.2006, 1.06855)` rad는 연동값 1.39954 rad로 원안이 유효하다. 반올림하면 `(201, 1069)` mrad, 정수식 결과 28,013으로 초과하므로 거부한다.
- **수정 전 식의 독립 재현**에서 float32 곱셈과 덧셈을 따로 반올림하면 정확한 경계인 `(outward, thigh) = (160, 1136), (180, 1103), (200, 1070)` mrad가 거부됐다. 양쪽을 합쳐 6건이다. JSON의 `legacy_nonfused_float32_false_rejects`는 이 과거 식을 재현한다.
- **M18 SIM 판정**은 위 식의 `outward`와 `thigh`가 모두 정수 mrad를 rad로 바꾼 float32 표현과 일치할 때 정수식으로 비교한다. 그 밖의 입력은 반올림 전·후가 모두 통과해야 한다. [판정 코드](../../ros_pkgs/hn_device/src/sim.cpp)와 [C++ 회귀시험](../../ros_pkgs/hn_device/test/test_sim.cpp)을 참조한다. 아래 Python 검사는 정수식과 프로필을 대조한다. C++ 회귀시험은 별도로 실행한다.

### 모터 최솟값과 최댓값을 정하기 위한 근거

URDF에는 GO-M8010-6의 감속비 6.33, 종아리 벨트비 1:1, 출력축 기준 23.7 N·m 및 30 rad/s가 기재되어 있다.
이 값은 모델의 가정이다. 연속 정격, 기계 스토퍼, 엔코더 원점과 전원 재투입 뒤의 절대 좌표는 별도 검증 대상이다.
[기존 보드 매핑](../../firmware/hn_link/include/hn_mapping.h)의 방향과 영점은 합성 시험값이다.

[장치 통합안](./device-integration.md)에 따라 회전자 변환은 MCU에서 한 번만 수행한다. 회전자각이 연속적으로 복원되고 선형 전달 관계가 검증된 경우에 한해
`θ = θ₀ + s × G × q`로 나타낼 수 있다. `q`는 출력축 rad, `θ₀`는 관절 0에서의 회전자각, `s`는 설치 방향, `G`는 전체 실효 전달비다.
부호가 음수면 두 끝점의 순서가 바뀐다. 엔코더가 한 바퀴마다 되감기거나 재기동 후 원점을 잃으면 단일 절대 구간을 이 식만으로 결정할 수 없다.

실물 설정 전에는 각 축의 보드·버스·모터 식별자, 축 방향, 원점 기준과 반복성, 전달계와 엔코더 좌표, 재기동 후 보정 유효성을 확인해야 한다.
별도로 조립체의 실제 양 끝과 연동 간섭, 배선 여유, 오차·지연·제동 여유를 측정하고 해당 기체의 한계 판본을 승인해야 한다.
승인된 범위를 축별로 변환한 뒤에도 앞다리의 두 축 연동 판정은 유지한다. **독립적인 모터 최솟값·최댓값 12쌍만으로는 이 조건을 표현할 수 없다.**

### 인계 JSON 재현

Python 3.10 이상과 PyYAML 6으로 실행한다. 단위시험은 pytest를 사용한다. `W`는 `44c6847`의 고정 URDF와 [정책 정의](https://github.com/HyperNova26/hypernova-robot/blob/44c6847207db06d232d8eee19bccab473123f815/policies/urdf_v1/policy_io.yaml#L63-L90)가 들어 있는 소스 디렉터리다. ROS·장치·동역학 시뮬레이터는 실행하지 않는다.

```bash
python3 -B tools/m18_joint_ranges.py --root "$W" --verify docs/architecture/m18-joint-ranges.json
HN_M18_ROOT="$W" python3 -B -m pytest -q -p no:cacheprovider tools/test/test_joint_ranges.py
```

인계 JSON과 원본 세 파일의 해시·축 대응을 대조했다. 12축의 하한·상한과 그 양옆 1 mrad를 각 6회씩, 총 72회 검사했다.
각 앞다리의 개별 한계 안에서 정수 mrad 격자 428,901쌍 중 402,297쌍이 허용되고 26,604쌍이 연동식으로 거부됐다.
두 앞다리의 합계 857,802쌍에서 정수식과 v0.1 수식의 불일치는 0건이었다. 이는 다리별 각도 판정 결과이며 전신 충돌이나 동적 안전성은 평가하지 않는다.

`--verify`를 생략하면 JSON을 표준 출력으로 생성한다. `--pose-mrad 파일`은 JSON의 `nominal_pose_mrad`와 같은 12개 관절 이름과 정수 값으로 된 객체를 검사한다.
종료 코드는 일치·허용 0, 위치 범위 위반 1, 입력 오류·판본 불일치 2다. 오류가 나면 원본 판본과 단위부터 대조한다. 도구는 기존 설정을 쓰거나 장치에 명령을 전송하지 않는다.
