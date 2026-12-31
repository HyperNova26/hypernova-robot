<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M19 · 보행 입력 전 상태 지연과 이동 허가 만료 검사

2026-12-31 · HYPER v1 한 대 · ROS 2 Jazzy · Nav2 · MuJoCo · [시스템 설계](./single-robot-patrol.md) · [인수 기준](./patrol-acceptance.md)

**캠퍼스 SIM에서 보행 입력을 적용하기 직전에 한 번 더 검사한다.** 로봇 상태, 진단, 이동 판정 중 하나라도 100 ms 이상 지났거나 속도 허가가 만료됐으면
그 주기부터 속도 입력을 0으로 바꾸고 Nav2 목표를 취소한다. 이 검사는 `--gait-fresh`로 선택한다. [M18](./m18-fastdds.md)의 동기 발행 기본값을 유지한다.

## 왜 적용 시점을 바꿨나

M18 최초 복합 시험 중 비동기 2회차의 귀환 구간에서 `STATE_STALE`이 발생했다. 1959번 주기에 속도 수신기가 가진 허가는 순찰 쪽 이동 판정보다 80 ms 더 최근에 발급됐다.
순찰 쪽 판정은 속도를 읽을 때 이미 108.56 ms가 지났다. 속도 입력 0.45 m/s를 적용한 뒤 주기가 끝날 때는 132.63 ms로 늘었고 다음 주기에 입력이 0이 됐다.
당시 일반 콜백 처리가 없던 9주기에도 [M17 보충 처리](./m17-refine.md)가 동작했다. 발행 방식이나 특정 큐가 원인이었다고 단정할 수 없다.

[기존 기록 대조](../../ros_pkgs/hn_patrol/test/freshness_baseline.py)에서 M18의 20회 전체에 100 ms 기준을 적용하면 이동 입력이 달라지는 시점은 위 한 주기였다.
기존 시간표를 고정한 계산이다. 이 결과만으로 당시 경로가 어떻게 바뀌었을지 예측할 수 없다.

## 관찰과 제어의 경계

1. [순찰 상태 관찰자](../../ros_pkgs/hn_patrol/hn_patrol/ros_nav.py)만 `/sim/m5/decision`을 깊이 1로 읽는다.
   현재 실행 ID와 더 큰 순번만 받고 원래 발급 시각을 보존한다. 다른 시험의 기본 깊이는 10이다.
2. [독립 속도 수신기](../../ros_pkgs/hn_patrol/hn_patrol/guarded_sim_nav.py)는 깊이 10에서 허가와 철회를 계속 순서대로 처리한다.
   관찰자는 허가를 발급하거나 연장할 수 없다. 같은 호스트의 단조 시계로 허가의 원래 만료 시각을 비교하며 최대 수명은 80 ms다.
3. [적용 전 검사](../../ros_pkgs/hn_patrol/test/planar_world.py)는 로봇 상태의 수신 시각, 진단의 평가 시각, 이동 판정의 발급 시각을 쓴다.
   [상태 유효 시간 120 ms에서 50 Hz 한 주기 20 ms를 남긴다](../../ros_pkgs/hn_patrol/hn_patrol/control.py). 미래·누락 시각도 통과하지 못한다.
   20 ms는 이 시험에서 정한 여유다. 운영체제의 스케줄링이나 물리 계산이 항상 그 안에 끝난다는 보장은 없다.
4. 허가를 읽은 뒤 적용 직전에 만료되면 [해당 세션의 재출발을 차단](../../ros_pkgs/hn_patrol/test/lease_trial.py)한다.
   입력 차단과 수신기의 만료 확인이 서로 다른 주기일 수 있다. 보류 사유, 목표 ID와 세대, 취소 완료, 몸체 및 관절의 정지를 따로 검사한다.

## 시험 결과

각 행은 별도의 기능 시험이다. 최종 22회 중 10회는 완주했고 12회는 계획대로 보류됐다. 자체 접촉은 없었다.
저장된 속도 입력으로 [물리 계산을 재생](../../ros_pkgs/hn_patrol/test/library_replay.py)해 800 Hz 관측 1,698,464단계가 일치하는지 확인했다.
재생할 때는 ROS 통신과 운영체제 스케줄링을 다시 실행하지 않는다.
[지도와 통행 금지 구역](../../ros_pkgs/hn_patrol/README.md), 지형 제한층, 팀 v0.1 관절 한계, 배터리 여유 10%를 유지했다.

| 조건 | 동기 | 비동기 | 관측 결과 |
| --- | --- | --- | --- |
| `delay20` | 2회 완주 | 2회 완주 | 12.44~12.48 m |
| `combined13` | 2회 완주 | 2회 완주 | 12.63~12.81 m, 마찰 0.55·적재 1 kg·자이로 잡음·20 ms 지연 |
| `library` | 270.405 m | 270.694 m | 귀환 오차 8.65 cm, 9.66 cm. 잔량 17.02%, 16.96% |
| `delay120` | 2회 보류 | 2회 보류 | 속도 수신 시점에 허가 만료를 확인한 주기부터 0 |
| `gap` | 2회 보류 | 2회 보류 | 순찰 관찰만 220 ms 중단. 속도 허가가 39.65~46.86 ms 남았을 때 차단 |
| `edge` | 2회 보류 | 2회 보류 | 속도를 읽고 적용하기 사이에 허가 만료. 수신기가 다음 주기에 만료를 확인하기 전에 차단 |

`gap`에서 차단 직전 이동 판정의 경과 시간은 100.35~118.53 ms였다. 모두 `STATE_WINDOW_SHORT`로 입력을 차단했다.
같은 주기의 물리 계산 뒤 순찰 엔진이 판정했을 때는 3회가 120 ms에 도달해 `STATE_STALE`로 보류됐고 1회는 `STATE_WINDOW_SHORT`를 유지했다.
수신이 복구된 뒤에도 자동 재출발하지 않았다.

`delay120`과 `edge`는 모두 `MOTION_LEASE_EXPIRED`로 보류됐다. 0 입력부터 몸체와 관절의 지속 정지 확인까지 시뮬레이션 시간으로 2.76~3.12초가 걸렸다.
전달 복구 후 같은 세션에서 무장·재개·귀환 요청을 모두 거부했다. 이 시간은 자세 안정화와 정지 확인 구간을 포함하며 실물 제동 시간으로 쓸 수 없다.

[별도 Fast DDS 시험](../../ros_pkgs/hn_patrol/test/decision_probe.py)에서는 정지 상태의 비활성 판정 7개를 20 ms 간격으로 보냈다.
콜백 처리를 미룬 후 한 번 읽으면 4회 모두 깊이 10은 순번 2(141 ms), 깊이 1은 순번 8(20~21 ms)을 관찰했다.
다른 실행 ID, 중복·역순 메시지는 무시했다. 실제 발행을 130 ms 멈추면 양쪽 모두 만료됐고 순번 9에서 회복했다.

## 검증에서 제외한 초기 묶음

- 최초 `gap` 4회 중 1회는 차단 후 보류 사유가 달라져 검사에 실패했다. 최초 기록에는 순찰 엔진의 판정 시각이 없었다.
  [차단과 판정 시각을 각각 기록](../../ros_pkgs/hn_patrol/test/freshness_trial.py)하고 원래 발급 시각으로 사유를 재계산해 4회를 다시 실행했다.
- 최초 `edge` 4회는 모두 정지했으나 마지막 회차 전에 입력 형식 검사가 추가돼 소스 해시가 달라졌다. 묶음 검사가 이를 거부했다.
  같은 버전으로 4회를 다시 실행했다. 두 초기 묶음은 각각 원래 판정과 함께 남겼다.
- 도서관 왕복은 별도 로컬 도메인에서 병렬로 한 쌍을 실행했다. 조건별 시험 시점과 코드 버전도 다르므로 발행 방식의 성능 우위는 판정하지 않았다.

## 재현

저장소 루트에서 [M18과 같은 환경](./m18-fastdds.md#재현)을 준비한다. 기본 조건은 `combined13` 두 쌍이다.
각 호출은 연속된 빈 로컬 도메인을 한 쌍당 두 개 사용한다. 1~4쌍을 지정할 수 있으며 두 쌍의 실행 순서는 동기 → 비동기 → 비동기 → 동기다.

```bash
runner=ros_pkgs/hn_patrol/test/verify_sim.sh
bash "$runner" --mock
for condition in combined13 delay20 delay120 gap edge; do
    bash "$runner" --gait-fresh "$condition" 2 || break
done
bash "$runner" --gait-fresh library 1
```

각 호출이 출력한 작업 디렉터리의 `freshness.json`에 모든 시도가 남는다. 예를 들어 `work`를 `gap` 작업 디렉터리로 설정하면
[기록 검사기](../../ros_pkgs/hn_patrol/test/freshness_audit.py)를 ROS 없이 실행할 수 있다.

```bash
test_dir=ros_pkgs/hn_patrol/test
python3 -B "$test_dir/freshness_audit.py" --name gap "$work"/gap-{sync-1,async-1,async-2,sync-2}
```

정지 메시지 시험은 ROS 2 Jazzy와 위 작업 디렉터리의 인터페이스·Nav2 환경을 불러온 뒤 별도의 빈 도메인에서 실행한다.

```bash
source tools/fastdds_sim.sh
export PYTHONPATH="$PWD/ros_pkgs/hn_patrol:${PYTHONPATH:-}"
ROS_DOMAIN_ID=73 python3 -B "$test_dir/decision_probe.py" > "$work/observer.json"
python3 -B "$test_dir/decision_probe.py" --verify "$work/observer.json"
```

순찰·게이트웨이 회귀시험은 1,067건을 통과했다. 기존 `--physics` 경로에서 자동·수동 전환과 정지 후 재개, 충전,
기울어짐·자세 붕괴·상태 지연과 발행기 종료를 확인했다. 평지 명령 재생의 귀환 오차는 5.92 cm였다.

## 제한

정책 4999의 원본 관절 목표는 도서관 왕복에서 동기 37,732회 중 37,515회, 비동기 39,097회 중 38,858회 팀 한계를 벗어났다.
목표를 보정한 비교용 SIM에 한정한 결과다. 재학습은 AI팀 범위로 두며 원본 정책과 실물 운용은 미승인이다.
CAN FD, STM32, 모터와 물리 비상정지는 시험하지 않았다.

지도 출처는 PAIR360(Kim et al., IEEE RA-L 2024, ODbL 1.0)과 팀 촬영본(2026-11-15)이다.
