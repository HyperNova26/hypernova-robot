# hn_sw_fake

2026-12-31 기준. **SW 노드 연결 시험용**입니다. 실기·시연에 쓰지 않습니다.

ROS팀이 각자 만든 노드를 시험용 브랜치에서 합쳐 같이 띄울 때, 아직 없는 노드의 출력을 "정상" 값으로 대신 냅니다. 안전 위협 관리는 입력이 하나라도 없으면 멈추므로(모르면 멈춤), 같이 시험하려면 빈 입력을 채워야 합니다.

| 파라미터 | 대신 내는 토픽 | 원래 내는 쪽 |
| --- | --- | --- |
| `cmd` | `/sw/control/cmd_vel_selected` (AUTO, 0.3 m/s) | 제어권명령관리 |
| `loco` | `/locomotion/status` (`WALKING`) | AICV 보행 상태 판정 |
| `device` | `/sw/device/fault` (정상, MCU 연결됨) | 장치연동 |
| `robot_state` | `/sw/state/robot` (명령 속도로 움직임, 배터리 90 %) | 로봇상태관리 |
| `targets` | `/ai/policy/joint_targets` (관절 12개, 값 0) | AICV 보행 정책 |

진짜 노드가 그 토픽을 내기 시작하면 해당 파라미터를 `false`로 줍니다.

## 실행

```bash
colcon build --base-paths ros_pkgs --packages-up-to hn_sw_fake
source install/setup.bash
ros2 launch hn_sw_fake sw_test.launch.py map_dir:=<지도 폴더>   # 안전·지도·임무 + 가짜 입력
ros2 launch hn_sw_fake sw_test.launch.py device:=false          # 장치 상태는 진짜 장치연동이 낼 때
```

팀원 노드는 `launch/sw_test.launch.py` 목록에 한 줄씩 더합니다.
