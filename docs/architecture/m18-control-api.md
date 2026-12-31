<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M18 · 자동 주행과 수동 조종의 공통 속도 제어

2026-12-31 · HYPER v1 한 대 · MOCK 및 localhost SIM · [시스템 설계](./single-robot-patrol.md)

**자동 주행과 수동 조종은 같은 기체 속도 함수를 사용한다.**
예를 들어 Nav2가 직진을 요청하고 운영자가 W를 누르면 두 입력은 각각 자기 제어권으로 심사를 받는다.
허가된 전진 속도는 둘 다 [`policy_input()`](../../ros_pkgs/hn_patrol/hn_patrol/control.py)에서 `forward()`를 거친다.
정책에 전달할 수 있는 값은 검사 시점의 유효한 명령 한 개다.
이 변경은 함수 호출 경계를 정리하며, 실행 시간의 단축은 별도 계측이 필요하다.

## 프로세스 내부 API

[`hn_patrol.control`](../../ros_pkgs/hn_patrol/hn_patrol/control.py)은 ROS 초기화, 토픽 발행, 소켓, CAN 입출력 없이 호출할 수 있다.
기체 좌표계에서 앞쪽이 +x, 왼쪽이 +y, 위에서 본 반시계 방향이 +yaw다.
반환 순서는 `(vx, vy, wz)`이고 단위는 각각 m/s, m/s, rad/s다.

~~~python
from hn_patrol.control import forward, keyboard, move, stop

assert forward(.45) == move(vx=.45) == (.45, 0., 0.)
pressed, candidate = keyboard({"W"}, deadman=True)
assert pressed and candidate == forward(.45)
assert keyboard({"W", "S"}, deadman=True) == (False, stop())
assert keyboard({"W"}, deadman=False) == (False, stop())
~~~

| 함수 | 동작 |
| --- | --- |
| `move(vx=0., vy=0., wz=0.)` | 기체 속도 후보를 만든다. 평면 속력 1 m/s, 회전 속력 1.5 rad/s를 넘거나 숫자가 유효하지 않으면 거부한다. |
| `forward(speed=.45)` | 0~1 m/s의 전진 후보를 만든다. 후진은 `move(vx=-.2)`처럼 부호를 명시한다. |
| `stop()` | 영속도 벡터를 만든다. 진행 중인 권한 철회에는 별도 STOP이나 데드맨 해제가 필요하다. |
| `keyboard(keys, deadman=..., speed=...)` | 현재 눌린 키를 `(pressed, candidate)`로 변환한다. 속도는 각 키의 기본값 이하로만 낮출 수 있다. 빈 입력, 여러 키, 알 수 없는 키, 잘못된 속도, 데드맨 해제는 `(False, stop())`을 반환한다. |
| `policy_input(lease, twist, received_ms, now_ms, closed=...)` | SIM 수신기에서 원래 이동 허가와 수신 속도를 대조한다. 수신기가 닫혔거나 검사에 실패하면 영속도를 반환한다. |

앞의 네 함수는 속도 후보를 만들며 권한을 획득하지 않는다.
실제 SIM 소비 시에는 [`GuardedSimNav.command_with_generation()`](../../ros_pkgs/hn_patrol/hn_patrol/guarded_sim_nav.py)이
수신 잠금 안에서 `policy_input()`을 호출한다. 기존 `Twist`와 이동 판정을 원래 정밀도로 대조한 뒤에만 정책 입력을 float32로 변환한다.
이후 지도·장애물·배터리·임무 상태 등 기존 거부 조건이 계속 적용된다.

## SIM 제어권과 정지

1. [`PatrolNav`](../../ros_pkgs/hn_patrol/hn_patrol/ros_nav.py)는 이전 목표의 종료와 실측 정지를 확인한 뒤 새 세대를 요청한다.
   수동 조종은 자동 임무를 보류한 상태에서만 획득한다.
2. AUTO는 Nav2의 `controller_server`가 발행한 `/cmd_vel_nav`만 사용한다.
   [`guard_nav`](../../ros_pkgs/hn_motion_guard/src/guard_nav.cpp)는 발행자와 시각을 확인하며 일반 요청으로 직접 보낸 NAV를 거부한다.
3. TELEOP은 `PatrolNav.teleop_keys(keys, deadman=..., generation=..., issued_ms=...)`를 호출한다.
   인수에는 입력을 관측한 세대와 같은 호스트의 단조 시각(ms)을 담는다. 이전 세대의 입력은 발행하지 않는다.
   반환값 `True`는 요청을 보냈다는 뜻이며 이동 허가는 이후에 결정된다.
   이 함수는 APP을 갱신하지 않는다. 획득 후 해제를 관측하고 다시 눌러야 이동할 수 있다.
4. [M3 Authority](../../ros_pkgs/hn_device/src/authority.cpp)는 M1 판단 120 ms, APP 1,500 ms, 이동 후보 200 ms,
   AUTO의 PERMIT 300 ms를 각각 검사한다. 각 기한에 도달하면 이미 만료된 상태다.
   발행 시점부터 최대 80 ms와 남아 있는 원래 기한 중 가장 이른 시각을 적용한다.
   SIM의 최종 회전 속력 한도는 1 rad/s다.
5. [`VelocityLease`](../../ros_pkgs/hn_patrol/hn_patrol/velocity_lease.py)는 `/cmd_vel`과 `/sim/m5/decision`을 대조한다.
   같은 속도를 다시 받더라도 이전 허가가 연장되지 않는다. 이동 중 데드맨을 놓거나 권한이 만료되면 정지 확인과 새 세대가 필요하다.

이 경로는 SIM의 보행 정책에 넘기는 기체 속도까지 다룬다. 관절 목표 보정, 토크 제한, 하위 장치의 허가 검사는 계속 별도 단계에서 수행한다.
이 모듈에는 실물 구동이나 장치 송신 기능이 없다.

## 가상 MCU의 관절 명령 API

M3의 [장치 프로세스](../../ros_pkgs/hn_device/src/hn_device.cpp)는 AUTO와 TELEOP 양쪽에서
[`prepare_joint_batch()`](../../ros_pkgs/hn_device/src/joint_control.cpp)를 직접 호출한다.
[함수 인수](../../ros_pkgs/hn_device/include/hn_device/joint_control.hpp)는 보드 프로필, 독립 수신한 허가 이력, 현재 시각·세대·피드백, 관절 응답, 결과 프레임 묶음이다.

- 장치가 발행자와 ACK를 확인한 뒤 함수가 원 허가를 한 번만 소비한다. 발급·표본·만료 시각과 [12축 목표](./m18-joint-ranges.md)를 검사한다.
- 피드백과 비콘이 유효해야 IF-12 프레임을 만든다. 거부 시 출력 묶음과 대기 허가를 비우고 호출자가 해당 세대를 철회해 STOP을 전송한다.
- 함수 내부에 별도 프로세스나 ROS 발행은 없다. 외부에서 임의로 관절을 구동할 수 있는 엔드포인트를 열지 않는다.
  M3 가상 MCU와 M5 속도 제어, 캠퍼스 MuJoCo는 각각 검증한다. 전체 경로의 통신 단계 감소나 속도 개선은 아직 측정하지 않았다.

### 두 토픽의 수신 순서

가상 장치가 수신한 마지막 속도 허가가 43번인데 그다음 관절 응답 44번의 콜백이 먼저 실행되는 경우를 관찰했다.
서로 다른 토픽이므로 동일한 발행 노드의 메시지여도 이 순서가 생길 수 있다. 원래 구현은 이 경우 즉시 세대를 철회했다.

1. 아직 관측하지 못한 순번에 대해 발행자·실행·세대·시각·피드백·관절 범위를 확인하고 유효한 응답 한 건만 보관한다.
   이 단계에서는 허가를 발급하거나 구동 프레임을 만들지 않는다. 기존 감시 시각도 갱신하지 않는다.
2. 독립 수신한 속도 허가와 전체 값이 일치하면 두 발행자를 확인하고 현재 시각으로 원래 승인 절차를 실행한다.
   대기 한도는 장치의 감시 주기 한 번인 5 ms다. 도착 시각부터 5 ms에 도달하거나 원래 만료 시각에 도달하면 사용할 수 없다.
3. 불일치, 두 번째 응답, 만료, 피드백 유실과 STOP에서 대기값을 폐기하고 철회한다. 세대 재설정 시에도 비운다.
   수신 직전의 피드백 공백은 새 상태가 도착해도 취소되지 않는다. 변경은 SIM에서만 적용한다.

## MOCK 화면과 키 입력

[`수동 조종`](../../ros_pkgs/hn_gateway/hn_gateway/static/index.html)에서 자동 실행을 보류하고 정지와 가상 화면을 확인한 뒤 **조종 준비**를 누른다.

| 키 | 동작 | 기본 속도 |
| --- | --- | --- |
| W 또는 ↑ | 전진 | 0.45 m/s |
| S 또는 ↓ | 후진 | 0.35 m/s |
| A 또는 ← | 왼쪽 이동 | 0.30 m/s |
| D 또는 → | 오른쪽 이동 | 0.30 m/s |
| Z 또는 X | 좌회전 또는 우회전 | 0.60 rad/s |

한 방향을 누르는 동안에만 명령을 갱신한다. 다른 방향을 동시에 누르면 입력을 해제하고 조종 준비를 다시 요구한다.
키를 놓거나 창이 포커스를 잃으면 해제를 보낸다. [게이트웨이](../../ros_pkgs/hn_gateway/hn_gateway/gateway.py)는 세션·순번·화면 티켓을 검사하며
원래 티켓으로부터 200 ms가 지나면 수동 이동을 중단한다. 웹 수동 조작은 MOCK 전용이다.
MOCK의 [기구학 시뮬레이터](../../ros_pkgs/hn_patrol/hn_patrol/sim.py)는 같은 속도 생성 함수를 사용하며 ROS 권한 시험과는 별도로 동작한다.

## 재현

저장소 루트에서 다음 명령으로 ROS 그래프 없이 검사한다.

~~~bash
PYTHONPATH=ros_pkgs/hn_patrol:ros_pkgs/hn_gateway python3 -B -m pytest -q -p no:cacheprovider \
  ros_pkgs/hn_patrol/test/{test_control,test_velocity_lease,test_engine,test_delay_trial}.py \
  ros_pkgs/hn_gateway/test/{test_gateway,test_sim_gateway}.py
~~~

[`test_control.py`](../../ros_pkgs/hn_patrol/test/test_control.py)는 메시지와 단조 시계를 대체해 두 제어 모드에서
같은 전진 함수가 호출되는지, 반올림 전 미세하게 다른 속도와 만료된 허가가 차단되는지 확인한다.
[`ros_patrol.py`](../../ros_pkgs/hn_patrol/test/ros_patrol.py)의 별도 localhost 통합 시나리오는 자동 경로를 취소하고
별도 세대에서 S 후진과 W 전진을 각각 0.20 m/s로 확인한다. 누른 상태로 인계된 입력과 이전 세대 입력을 차단하고
해제·재입력·실측 정지 후에만 다음 조종권과 순찰 재개를 허용한다.
