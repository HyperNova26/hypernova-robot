# hn_safety

2026-12-23 기준 **뼈대**입니다. 안전 위협 관리 노드로, 모든 이동 명령과 관절 명령이 이 노드를 거칩니다(인터페이스 명세 2.3). 지금은 명령을 그대로 통과시키고, 위험 신호가 오면 멈추는 것까지만 합니다.

## 주고받는 것

토픽, 타입, QoS는 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)을 따릅니다.

| 방향 | 토픽 | 타입 | 상대 |
| --- | --- | --- | --- |
| 받기 | `/sw/control/cmd_vel_selected` | `SelectedSafeCmd` | 제어권명령관리 |
| 받기 | `/locomotion/status` | `LocomotionStatus` | 보행 상태 판정 (AICV) |
| 받기 | `/ai/policy/joint_targets` | `JointTargets` | 보행 정책 (AICV, 확인 전) |
| 받기 | `/sw/device/fault` | `DeviceFault` | 장치연동 |
| 받기 | `/sw/state/robot` | `RobotState` | 로봇상태관리 |
| 내기 | `/cmd_vel` | `geometry_msgs/Twist` | 보행 정책 (AICV) |
| 내기 | `/sw/safety/verdict` | `SafetyVerdict` | 제어권명령관리 |
| 내기 | `/sw/safety/joint_cmd` | `JointCommand` | 장치연동 |
| 내기 | `/sw/safety/hazard` | `HazardState` | 관제 앱, 임무경로관리 |

## 지금 하는 판단

| 상황 | 동작 |
| --- | --- |
| E-stop 눌림 | `TYPE_ESTOP`(CRITICAL), 정지, 관절 `MODE_DAMP` |
| MCU 연결이 `LINK_CONNECTED`가 아님(끊김·모름) | `TYPE_MCU_LINK_LOSS`, 정지, 관절 `MODE_DAMP` |
| 모터 고장 코드가 0이 아님 / 긴급 오류 | `TYPE_DEVICE_FAULT`(ERROR / CRITICAL), 정지, 관절 `MODE_DAMP` |
| 걷기 상태 300 ms, 장치 상태 300 ms, 로봇 상태 200 ms 넘게 안 옴, 또는 `CODE_STALE_INPUT`, 실제 속도가 `VALID` 아님 | `TYPE_STALE_INPUT`, 정지 |
| `CODE_TILTING` | `TYPE_TILTING`, 정지 |
| `CODE_FALLEN` | `TYPE_FALLEN`, 정지. 다시 서도 운영자가 재개(제어권 모드 PAUSED → AUTO/TELEOP)할 때까지 유지 (R-12) |
| 0.1 m/s 이상 명령인데 실제 0.02 m/s 미만이 3 s (R-10) | `TYPE_STALLED`, 정지 |
| 실제 속도 0.02 m/s, 0.05 rad/s 미만이 0.5 s | `SafetyVerdict.stop_confirmed = true` |
| 이동 명령이 100 ms 넘게 안 옴, 또는 `stop = true` | 속도 0 |
| 관절 목표가 100 ms 넘게 안 옴 | `JointCommand.MODE_DAMP` |

위험이 있어도 장치 문제(E-stop, MCU 끊김, 모터 고장)가 아니면 관절 명령은 정책 출력을 그대로 넘깁니다(`MODE_ACTIVE`). 속도 0을 받은 정책이 균형을 잡아야 하고, 기운 상태에서 힘을 빼면 쓰러지기 때문입니다.

시간 기준은 모두 임시값이고 파라미터(`cmd_timeout_s`, `loco_timeout_s`, `targets_timeout_s`, `device_timeout_s`, `state_timeout_s`, `rate_hz`)로 바꿀 수 있습니다. 장치 상태 끊김(300 ms)은 계약 문서 시간 기준 표에 없어서, 다른 항목처럼 주기(10 Hz)의 3번으로 두었습니다. 메시지 번호는 코드에 숫자로 쓰지 않고 `hn_interfaces` 상수 이름으로 찾습니다.

## 아직 안 하는 것

- 관절 범위 검사(R-09), 위치 상실 판단(R-13)
- 장치 문제 때 `MODE_DAMP` 대신 `MODE_CUT`(토크 차단)을 쓸지: 장치연동·펌웨어팀 확인 전
- CONTROL QoS의 deadline

## 실행과 시험

```bash
colcon build --base-paths ros_pkgs --packages-up-to hn_safety
source install/setup.bash
ros2 launch hn_safety safety.launch.py                  # 설정: config/safety.yaml
ros2 launch hn_safety safety.launch.py use_sim_time:=true config:=<다른 설정 yaml>
python3 -m pytest ros_pkgs/hn_safety/test   # 판단 로직만, ROS 없이
```

걷기 상태, 장치 상태, 로봇 상태가 모두 들어와야 움직입니다. 셋 중 하나라도 없으면 계속 정지합니다.
