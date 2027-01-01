# hn_control

2026-12-27 기준 **뼈대**입니다. 제어권명령관리 노드로, 지금 모드에 맞는 이동 명령 하나만 골라 안전 위협 관리로 넘깁니다.

| 모드 | 넘기는 명령 |
| --- | --- |
| AUTO | 자동 주행(Nav2) |
| TELEOP | 조이스틱 |
| 그 밖 (IDLE, PAUSED) | 정지 (`stop = true`) |

명령이 200 ms(임시값) 넘게 끊기거나, 조종 버튼(`deadman`)을 놓으면 속도 0을 보냅니다.

## 주고받는 것

토픽, 타입, QoS는 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)을 따릅니다.

| 방향 | 이름 | 타입 | 상대 |
| --- | --- | --- | --- |
| 받기 | `/cmd_vel_nav` | `geometry_msgs/Twist` | Nav2 (AICV 합의 전) |
| 받기 | `/sw/control/teleop` | `TeleopCmd` | 관제 앱 |
| 받기 | `/sw/safety/verdict` | `SafetyVerdict` | 안전 위협 관리 (지금은 로그만) |
| 받기 (서비스) | `/sw/control/request_mode` | `RequestMode` | 관제 앱 |
| 내기 | `/sw/control/cmd_vel_selected` | `SelectedSafeCmd` | 안전 위협 관리 |
| 내기 | `/sw/control/state` | `ControlState` | 관제 앱, 임무경로관리 |

## 실행과 시험

```bash
colcon build --base-paths ros_pkgs --packages-up-to hn_control
source install/setup.bash
ros2 launch hn_control test_alone.launch.py
python3 -m pytest ros_pkgs/hn_control/test   # 고르는 로직만, ROS 없이
```

`test_alone.launch.py`는 가짜 자동 주행(0.3 m/s)과 가짜 조이스틱(0.1 m/s)을 같이 보내면서 모드를 바꾸고, 맞는 명령이 나오는지 출력합니다. 실제 로봇이 연결된 곳에서는 켜지 않습니다.

## 아직 안 하는 것

- 일시정지 뒤 재개(`REQUEST_RESUME`). 지금은 거절하고, STOP 뒤 다시 시작해야 합니다.
- AUTO·TELEOP 시작 조건 확인(승인된 임무, 보행 준비, 위치, 배터리)
- 안전 판정에 따른 자동 일시정지, ESTOP·ERROR 모드
- 앱 연결 끊김(`/sw/app/heartbeat`), 다른 앱이 조종권을 가져가려 할 때의 거절, 같은 `request_id` 중복 처리
- 임무 실행 action(`/sw/control/execute_mission`)
- CONTROL QoS의 deadline
