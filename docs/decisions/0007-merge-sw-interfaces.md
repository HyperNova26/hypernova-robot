# ADR-0007: SW·AICV 인터페이스를 hn_interfaces 하나에 두고, 토픽 접두어로 팀을 나눈다

- 상태: **Proposed**
- 제안: 2026-12-17 (SW 쪽에서 제안. AICV팀과는 아직 합의하지 않았습니다)
- 관련: [ADR-0004](./0004-locomotion-status-topic.md)(다시 볼 조건에 `LocalizationStatus`를 한 패키지에 둘지 나눌지가 있음. 같은 질문을 SW 정의에 적용), [`hn_interfaces`](../../ros_pkgs/hn_interfaces/README.md), [SW 인터페이스 계약](../interfaces/sw-contract.md), PR #28

## 배경

2026-11-22에 SW팀 정의를 `hn_sw_msgs` 패키지로 따로 만들었습니다. 그때 AICV의 `hn_interfaces`는 `main`에 없는 브랜치에만 있어서, 같은 패키지에 넣으면 병합 충돌이 날 것이었습니다. PR #32로 `hn_interfaces`가 `main`에 들어오면서 이 이유는 없어졌습니다.

그 뒤 두 패키지의 경계가 계약 한가운데를 지나게 되었습니다.

- `hn_sw_msgs`는 `hn_interfaces`에 의존했습니다(`JointCommand.targets`가 `hn_interfaces/JointTargets`, 시험이 `LocalizationStatus` 상수를 읽음).
- AICV가 내거나 받는 SW 제안 3개(`JointTargets`, `InspectionDetection`, `RegisterMap`)를 2026-12-16에 `hn_interfaces`로 옮기면서, `RegisterMap`은 순환 의존을 피하려고 `Reason` 대신 문자열 두 칸으로 풀어야 했습니다.
- 두 패키지의 시험 파일 이름이 같아 한 번에 돌리려면 pytest 옵션이 필요했습니다.

토픽 이름도 정해야 했습니다. 그때까지 `/hn/`은 "SW 토픽"을 뜻했지만, `hn`은 프로젝트 이름이라 팀을 구분하는 표시로 읽히지 않고, AICV가 내는 SW 제안 토픽(`/hn/policy/joint_targets` 등)에도 붙어 있었습니다.

## 검토한 선택지

**A. 두 패키지를 유지한다.** 팀별 소유가 패키지로 드러납니다. 대신 의존이 한 방향으로 묶여 있어 경계를 넘는 정의마다 어디에 둘지, 순환을 어떻게 피할지를 다시 정해야 합니다.

**B. `hn_interfaces` 하나로 합친다.** 의존과 순환 문제가 사라지고, 빌드와 시험이 하나가 됩니다. 대신 AICV 패키지 규칙(번호·필드 변경은 ADR)이 SW 정의에도 걸리고, SW 정의를 바꿔도 `hn_interfaces`를 쓰는 모든 쪽(`hn_robot_state`, 시뮬레이터 하네스, S-005 대시보드를 띄우는 `foxglove_bridge` 환경)이 다시 빌드해야 합니다.

**C. 새 이름의 공통 패키지를 만들고 둘 다 옮긴다.** B와 같은 효과지만, 이미 `hn_interfaces/msg/LocomotionStatus`를 쓰는 코드와 대시보드 설정을 모두 바꿔야 합니다.

팀 표시를 타입 이름에 넣는 방법(`msg/sw/RobotState.msg`)도 확인했습니다. Jazzy에서 빌드는 되지만 타입 이름은 그대로 `<패키지>/msg/RobotState`이고 하위 폴더는 이름에 들어가지 않아서(2026-12-17 호스트 Jazzy에서 시험), 팀 표시는 토픽 이름에만 둘 수 있습니다.

## 결정

B로 가고, 아래를 제안합니다. 합의 전까지는 `Proposed`입니다.

- SW 정의 28개(msg 22, srv 5, action 1)를 `hn_interfaces`로 옮기고 `hn_sw_msgs`를 지웁니다. 필드, 상수, 번호는 바꾸지 않습니다. 패키지 이름의 `hn_` 접두어는 유지합니다(ROS 패키지 이름은 모든 workspace에서 하나의 이름 공간을 쓰기 때문입니다).
- 새로 정의하는 토픽·서비스·action 이름의 `/hn/` 접두어를 **내는 팀** 기준으로 바꿉니다.
  - SW 모듈과 관제 앱이 내는 것(서비스는 부르는 쪽): `/sw/...` (예: `/sw/state/robot`, `/sw/control/request_mode`)
  - AICV가 내는 것(서비스는 부르는 쪽): `/ai/...` (`/ai/policy/joint_targets`, `/ai/inspection/detection`, `/ai/map/register`)
- 이미 쓰는 AICV 토픽(`/localization/*`, `/locomotion/status`, `/sim/inject_fault`)과 Nav2·ROS 표준 이름(`/cmd_vel`, `/map`, `/tf`, `/initialpose` 등)은 바꾸지 않습니다.
- QoS, 주기, 끊김 판단 시간은 지금처럼 [SW 인터페이스 계약](../interfaces/sw-contract.md)에 둡니다.

## 결과

- 의존 방향과 순환 문제가 없어집니다. `RegisterMap`의 사유를 다시 `Reason`으로 쓸 수 있지만, 응답 필드를 바꾸는 일이라 이 ADR에서는 하지 않았습니다.
- `hn_interfaces` README의 규칙(번호·필드 변경은 ADR)이 SW 정의에도 걸립니다. SW 정의를 바꾸는 일이 한 단계 느려집니다.
- SW 정의를 바꾸면 `hn_interfaces`를 쓰는 AICV 쪽도 다시 빌드해야 합니다. 지금은 SW 정의를 쓰는 노드가 없어 비용이 작습니다.
- `/sw/`, `/ai/`는 지금 한 이름이 아니라 앞으로 이름 짓는 규칙입니다. AICV가 내는 SW 제안 토픽 3개의 최종 이름은 AICV가 정합니다.
- 토픽 이름이 바뀌었지만 이 이름을 쓰는 코드는 아직 없어서 고친 코드는 없습니다. 문서와 메시지 주석만 고쳤습니다.
- 아직 `main`에 없는 `feat/localization-status-fields`는 `hn_interfaces`의 README와 시험을 고치므로, 병합할 때 충돌을 풀어야 합니다.

## 다시 볼 조건

- AICV팀이 패키지를 팀별로 나누기를 원하거나, `/ai/` 접두어 대신 다른 이름을 정할 때.
- SW 정의 변경이 잦아 AICV 쪽 재빌드 비용이 커질 때.
- 실기 배포에서 팀별로 패키지 버전을 따로 올려야 할 때.
- AICV팀이 동의하면 `Accepted`로 바꿉니다. 그 전에는 바꾸지 않습니다.
