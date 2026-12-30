<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HYPER v1 관절 운용 한계 v0.2 · 시뮬레이션 학습 후보

2026-12-30 · SW팀 · [설정 JSON](../../policies/hyper/joint_limits_v0.2_sim.json) · [기존 v0.1](./hyper-joint-limits.md) · [정적 검사 결과](./hyper-joint-limits-v0.2-static.json)

**결정** — SW팀은 학습에 필요한 동작을 확보하면서 기구 간섭과 구동기 한계에 여유를 두는 범위를 정한다.
이번 비교에서는 hip의 안쪽 움직임만 앞 0.05 rad, 뒤 0.10 rad 더 허용한다.
AI팀은 v0.2를 명시적으로 선택해 재학습을 비교할 수 있다. **M3의 차단 기준은 v0.1을 유지한다.**
정책 4999는 두 판본 모두에서 그대로 사용할 수 없다. 실기 한계와 새 정책의 학습 성능은 미확정이다.

## SW팀이 지정한 비교 범위

단위는 출력축 rad다. 아래 hip은 양쪽 모두 바깥쪽이 양수다. 왼쪽은 원래 부호, 오른쪽은 부호를 반전한다.
명령 범위는 PD에 들어갈 목표각에 적용한다. 학습 페널티는 시뮬레이터가 관측한 실제 관절각에서 계산한다.

| 관절 | 기준 자세 | v0.1 명령 | v0.2 명령 | v0.2 학습 페널티가 없는 구간 |
| --- | ---: | --- | --- | --- |
| 앞 hip | 0.10 | −0.15 ~ 0.30 | **−0.20 ~ 0.30** | −0.15 ~ 0.25 |
| 뒤 hip | 0.10 | −0.15 ~ 0.30 | **−0.25 ~ 0.30** | −0.20 ~ 0.25 |
| 앞 thigh | 0.80 | 0.25 ~ 1.20 | 0.25 ~ 1.20 | 0.30 ~ 1.15 |
| 뒤 thigh | 1.00 | 0.30 ~ 1.40 | 0.30 ~ 1.40 | 0.32 ~ 1.30 |
| 전체 calf | −1.50 | −2.10 ~ −0.90 | −2.10 ~ −0.90 | −2.00 ~ −1.00 |

앞다리에는 `thigh + 1.65 × max(바깥쪽 hip, 0)`도 적용한다. 명령 상한은 1.40 rad이고 페널티는 1.38 rad 초과부터 준다.
각 축의 목표를 먼저 제한한 다음 보정된 hip으로 thigh 상한을 다시 계산한다. hip의 양쪽 끝에는 기존 0.05 rad의 학습 여유를 유지했다.
표의 학습 구간에 0.9를 다시 곱하지 않는다.

## Go2에서 참고한 내용

- [Unitree Go2 로봇 설정](https://github.com/unitreerobotics/unitree_rl_lab/blob/main/source/unitree_rl_lab/unitree_rl_lab/assets/robots/unitree.py#L87-L119)과
  [행동 설정](https://github.com/unitreerobotics/unitree_rl_lab/blob/main/source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/go2/velocity_env_cfg.py#L190-L197)을 기준으로
  HYPER가 이미 쓰는 기본각, 행동 배율 0.25, 시뮬레이션 PD 이득 25와 0.5를 유지했다.
- [Unitree의 보상 설정](https://github.com/unitreerobotics/unitree_rl_lab/blob/main/source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/go2/velocity_env_cfg.py#L252-L285)은 관절 위치 한계에 −10을 적용하며 기준 자세 이탈과 토크도 별도로 평가한다.
  [HYPER 기준 커밋의 보상 설정](https://github.com/HyperNova26/hypernova-robot/blob/44c6847207db06d232d8eee19bccab473123f815/policies/common/rewards.py#L91-L120)에서는 위치 한계 항의 가중치가 0이다.
  따라서 명시적인 학습 페널티가 필요하다.
- [Go2 URDF의 무릎](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/go2_description/urdf/go2_description.urdf#L154-L160)은 45.43 N·m, 15.70 rad/s다.
  [HYPER v1 URDF](https://github.com/HyperNova26/hypernova-robot/blob/44c6847207db06d232d8eee19bccab473123f815/description/hn_v1_hyper/hypernova_hyper.urdf#L1-L12)는 무릎 벨트 1:1, 전 축 23.7 N·m, 30 rad/s로 모델링한다.
  HYPER의 URDF 각도 한계도 Go2에서 가져왔다. 실제 스토퍼와 배선 여유는 별도 측정해야 한다.

## 형상으로 제외한 후보

[검사 도구](../../tools/check_hyper_joint_limits.py)는 로봇 기준 커밋 `44c6847`의 URDF와 충돌 mesh 36개의 해시를 확인한다.
MuJoCo 3.12.0에서 발 작업공간 13,860개를 모두 보존했다. 단일 다리·여섯 쌍 격자, 상하한 조합, 난수와 아래 세 자세를 제한한 결과까지
**263,009회 평가에서 비인접 관통 0건**, 보고된 최소 간격은 몸통과 앞 허벅지 사이 **2.267 mm**였다. 중복 자세가 포함될 수 있다.

| 제한 적용 전 검출을 확인한 자세 · 나머지는 기준각 | 모델에서 겹친 부분 | 관통 깊이 |
| --- | --- | ---: |
| FL hip 0.30, thigh 1.20 | 몸통과 앞 허벅지 | 6.47 mm |
| FL (0, 1.25, −0.90), RL (−0.01838, 0.30, −1.58653) | 같은 쪽 앞발과 뒷발 | 4.01 mm |
| RL hip −0.453, RR hip +0.402 | 양 뒷발 | 27.67 mm |

두 번째 자세 때문에 앞 thigh 상한을 1.20으로 유지했다. 세 번째 자세는 서로 다른 시점의 정책 출력을 조합한 반례다.
관절별 극값을 합치면 원래 동작에서 나오지 않은 간섭 자세까지 허용할 수 있다.

뒤 hip의 내전 상한을 정할 때 양 발을 구로 보고 좌우 간격도 비교했다.
calf 상한 −0.90에서 두 링크의 최대 도달 길이 `L = √(a² + b² + 2ab cos(0.90))`는 0.37508 m다.
양쪽을 안으로 최대 h만큼 모을 때 발 사이 가로 여유의 하한을
`2 × (0.0474993 + 0.0958 cos(h) − L sin(h) − 0.025)` m로 잡았다.
h가 0.25면 45.05 mm, 0.28이면 21.83 mm다. 뒷발 여유가 더 큰 0.25를 골랐다.
앞 hip은 0.20만 허용해도 아래 세 직진 조건에서 보정 비율이 줄었다.

인접 링크는 조립 부품과 볼록 형상 근사의 영향으로 중립 자세에서도 별도 조회 시 36쌍이 겹친다.
기본 충돌 필터는 인접·고정 링크를 제외한다. 위 수치는 표본 검사 결과로, 실제 공차·제동거리나 연속 동작의 최소 간격을 보증하지 않는다.

## 정책 4999 폐루프 비교

합성 평지에서 같은 초기 자세로 각 조건을 10초씩 실행했다. 각 실행은 정책 500스텝, 물리 8,000스텝이다.
원본과 두 제한 판본에서 매번 바뀐 자세로 관측을 다시 만들었다. 보정한 값은 해당 스텝의 PD 목표에만 사용했고 원시 행동을 다음 관측에 유지했다.
모든 비교는 MuJoCo 안에서 끝나며 가상 MCU로 명령을 보내지 않는다.

| 전진 명령 | 판본 | 1초 이후 몸체 평균 전진 속도 | 10초 후 횡변위 | 보정된 축 표본 비율 | 보정한 정책 스텝 |
| ---: | --- | ---: | ---: | ---: | ---: |
| 0 | 세 조건 동일 | 0.0000 m/s | −0.0002 m | 제한 두 판본 0% | 0/500 |
| 0.25 | 원본 | 0.2572 m/s | +0.1449 m | — | — |
| 0.25 | v0.1 | 0.2549 m/s | +0.1918 m | 33.23% | 493/500 |
| 0.25 | v0.2 | 0.2636 m/s | +0.0024 m | 24.37% | 481/500 |
| 0.35 | 원본 | 0.3543 m/s | −0.0029 m | — | — |
| 0.35 | v0.1 | 0.3473 m/s | +0.3706 m | 33.98% | 493/500 |
| 0.35 | v0.2 | 0.3520 m/s | +0.0762 m | 26.20% | 484/500 |
| 0.50 | 원본 | 0.4971 m/s | −0.0071 m | — | — |
| 0.50 | v0.1 | 0.4845 m/s | −0.0924 m | 38.35% | 495/500 |
| 0.50 | v0.2 | 0.4907 m/s | +0.1431 m | 27.98% | 490/500 |

축 비율의 분모는 12축 × 500회다. 정책 스텝은 한 축이라도 보정되면 한 번 센다.
v0.2에서 세 직진 조건의 보정 비율이 낮아졌다. 0.50 m/s에서는 v0.1보다 절대 횡변위가 5.1 cm 커졌다.
정지는 처음부터 0을 명령한 시험이다. 주행 중 정지나 비상정지 성능을 평가하지 않았다.

- 12회 모두 낙상, 자기접촉, 모델 관절각 초과와 속도별 모터 토크 포화는 0건이었다.
  물리 스텝별 실제 자세를 별도 모델로 다시 검사했을 때 5 mm 미만 비인접 근접도 없었다. 두 판본의 보정된 목표를 1 mrad로 반올림한 후 명령 위반은 0건이었다.
- v0.2의 0.50 m/s 시험에서 최대 토크 13.08 N·m, 최대 각속도 10.15 rad/s, 속도·방향별 가용 토크 대비 최대 요청 55.19%였다.
  실제 각도와 URDF 상하한 사이 최소 차이는 0.3115 rad였다. 연속 전류와 발열은 이 모델로 판정할 수 없다.
- 같은 시험에서 목표각은 모두 제한을 지켰지만 실제 각도는 8,000회 중 7,757회에 적어도 한 축이 명령 구간을 벗어났다.
  앞다리 결합식도 25회, 최대 0.0256 rad 넘었다. 명령 구간과 실제 각도의 안전 판정을 분리해야 한다.
- [M2의 원본 200스텝](../../ros_pkgs/hn_device_protocol/README.md)을 그대로 대조하면 v0.1은 195회, v0.2는 188회 위반한다.
  두 판본 모두 여섯 번째 FL calf 목표 −0.886257 rad가 첫 위반이다. M3의 `TARGET_LIMIT` 차단을 유지한다.

## AI팀의 학습 비교와 승인 조건

[PyTorch 적용 코드](../../policies/hyper/joint_limits_torch.py)는 각 환경의 마지막 차원에 12축이 있는 텐서를 받는다.
이름 순서가 다른 관측과 행동은 먼저 같은 순서로 정렬한다. 아래 객체는 환경 초기화 때 한 번 만든다.

```python
from policies.hyper.joint_limits_torch import HyperJointLimits

limits = HyperJointLimits(
    joint_names, profile_path="policies/hyper/joint_limits_v0.2_sim.json",
    device=actual_q.device, dtype=actual_q.dtype,
)
target = limits.target_from_action(raw_action)
# target을 시뮬레이터 PD에 넣고 한 주기 적분한 후 새 관측각으로 평가한다.
joint, front = limits.soft_loss(next_actual_q)
reward = reward - w_joint * joint - w_front * front
```

이미 기본각과 배율을 적용한 경로라면 `limits.project(q_target)`만 호출한다.
기존 235차원 관측과 원시 `last_action`을 유지한다. 실제 각도를 강제로 잘라내지 않는다.
학습·평가·내보내기·배포에서 같은 판본과 처리 순서를 사용하고, 전송 직전에도 반올림 전후의 명령을 검사한다.
보조 모듈을 추가한 상태이며 기존 Isaac Lab 학습 경로에 자동으로 연결되지 않는다.

**가중치 선정 실험** — 0.50 m/s의 v0.2에서 매 제어 주기 끝의 관절별 초과량 합은 평균 0.31568 rad였다.
여기에 Go2의 가중치 −10을 그대로 쓰면 평균 −3.16이다. HYPER의 선속도·회전속도 추종 보상 합의 최대 +2.25보다 크다.
같은 시간 배율을 적용하기 전의 단순 비교이며, 재학습 시 분포는 달라진다.
첫 비교에서는 두 양의 계수를 각각 0.5로 시작해 관절별 평균 감점을 약 0.16으로 두는 안을 제안한다.
앞다리 연동 초과는 별도로 기록하고, 학습이 안정되면 각 계수를 독립적으로 조정한다. 가중치 선택과 학습은 AI팀이 맡는다.

| 판정 | 확인할 내용 |
| --- | --- |
| 학습 가능성 | 동일한 환경·학습량·시드 3개 이상으로 기존 설정, 명령 제한만 적용, 제한과 페널티를 함께 적용한 경우를 비교한다. 수치 발산, 학습 중단, 조기 종료율, 수렴까지의 스텝을 기록한다. |
| 보행 성능 | 같은 시드와 미사용 지형에서 직진·회전·정지·경사·외란 회복을 평가한다. 속도·회전 오차, 횡변위, 낙상률과 명령 보정 비율·최대 수정량을 함께 비교한다. 보정 감소만으로 채택하지 않는다. |
| 물리 여유 | 평가 중 금지 자기접촉·모델 각도 초과·전송 전후 명령 위반은 0건이어야 한다. 실제 각도 초과, 토크 포화와 지속 시간, 간격 최솟값을 따로 기록한다. |
| 실기 전환 | SW팀이 출력축 영점·방향, 스토퍼·배선·인접 CAD, 공차, 추종 오차, 지연과 제동 중 추가 이동량, 연속 전류·열·벨트 하중을 확인한다. 양방향 실측 한계에서 이 여유를 확보할 때까지 `physical_rad=null`, `hardware_approved=false`를 유지한다. |

## 재현

저장소 루트에서 실행한다. 기존 [M3 물리 시험](../../ros_pkgs/hn_device/README.md)이 만든 작업 경로가 있으면 첫 블록 대신 그 경로를 `work`로 지정할 수 있다.
새로 준비할 때는 로컬 Git 객체, Python 3.12, MuJoCo 3.12.0, NumPy 1.26.4와 PyYAML이 필요하다.
가중치 변환과 단위 시험에는 PyTorch 2.10 CPU를 사용했다. 별도 환경이면 `HN_ACTOR_PYTHON`에 그 실행 파일을 지정한다.

```bash
set -eo pipefail
work=$(mktemp -d)
export OPENBLAS_NUM_THREADS=1 MUJOCO_GL=disable
git archive 44c6847207db06d232d8eee19bccab473123f815 \
  policies/route_walk policies/urdf_v1 description/hn_v1_hyper tools/map/synthetic_hfield_scene.py \
  | tar -x -C "$work"
python3 -B "$work/tools/map/synthetic_hfield_scene.py" --kind flat --out "$work/flat"
"${HN_ACTOR_PYTHON:-python3}" -B "$work/policies/route_walk/export_actor.py" \
  "$work/policies/urdf_v1/policy_io.yaml" \
  "$work/policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt" "$work/actor.npz"
```

```bash
out=$(mktemp -d)
candidate=policies/hyper/joint_limits_v0.2_sim.json
python3 -B tools/check_hyper_joint_limits.py --config "$candidate" --collision \
  --source-root "$work/description/hn_v1_hyper" --output "$out/static.json"
for speed in 0 0.25 0.35 0.5; do
  python3 -B tools/simulate_joint_limits.py --root "$work" --steps 500 --speed "$speed" \
    --profile policies/hyper/joint_limits_v0.1.json --profile "$candidate" --out "$out/$speed.json"
done
OMP_NUM_THREADS=1 "${HN_ACTOR_PYTHON:-python3}" -B -m unittest -v tools.test_hyper_joint_limits_torch
echo "$out"
```

시험 결과는 새 임시 디렉터리에만 쓴다. 비교 도구는 실패 사례도 기록하므로 종료 코드만으로 판정하지 않는다.
`baseline_if_projected`는 원본 기록에 대한 가상 보정이고 `closed_loop_projection`은 실제로 보정한 폐루프 결과다.
원본 actor SHA-256은 `8a2f2cb2bc79ab009acc204e75d69c24b6ef9963d126e8b36ef42a1d3baa2e91`이다.
두 번 준비한 환경에서 12개 실행의 보행 지표와 보정 결과가 일치했다. CPU 단위 시험 8개를 통과했다.
PPO 재학습, GPU 학습 성능, 캠퍼스 지형과 실물 구동은 이번 평가 범위에 포함하지 않았다.
