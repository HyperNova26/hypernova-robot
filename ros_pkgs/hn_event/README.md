# hn_event

2027-01-01 기준 **뼈대**입니다. 이벤트·점검 관리 노드로, 점검 대상마다 결과를 적고 이상이 있으면 관제 앱에 알립니다.

| 일어난 일 | 하는 일 |
| --- | --- |
| 점검 장소에 도착함 | `ARRIVED_UNCHECKED`(도착, 미확인) |
| 도착하지 못하고 넘어감 | `UNVISITED`(미방문) |
| 점검 결과가 이상 없음 | `CHECKED`(점검 완료) |
| 점검 결과가 이상 있음 | `CHECKED` + 이벤트 한 건 |
| 판정하지 못함 (`UNKNOWN`) | 그대로 둠 |
| 운영자가 확인함 | 같은 이벤트를 `acknowledged = true`로 다시 보냄 |

같은 점검 결과가 다시 와도 이벤트 번호가 같아서 한 건입니다 (R-18).

## 주고받는 것

토픽, 타입, QoS는 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)을 따릅니다.

| 방향 | 이름 | 타입 | 상대 |
| --- | --- | --- | --- |
| 받기 | `/sw/mission/waypoint_event` | `WaypointEvent` | 임무경로관리 |
| 받기 | `/ai/inspection/detection` | `InspectionDetection` | AICV (확인 전) |
| 받기 (서비스) | `/sw/event/ack` | `AckEvent` | 관제 앱 |
| 내기 | `/sw/inspection/target_result` | `TargetResult` | 임무경로관리 |
| 내기 | `/sw/event/stream` | `Event` | 관제 앱 |

## 실행과 시험

```bash
colcon build --base-paths ros_pkgs --packages-up-to hn_event
source install/setup.bash
ros2 launch hn_event test_alone.launch.py
python3 -m pytest ros_pkgs/hn_event/test   # 판단 로직만, ROS 없이
```

`test_alone.launch.py`는 가짜 도착 알림, 점검 결과, 운영자 확인을 차례로 보내고 반응이 맞는지 출력합니다. 실제 로봇이 연결된 곳에서는 켜지 않습니다.

## 아직 안 하는 것

- 노드를 껐다 켜면 일지와 이벤트가 사라집니다(파일 저장 없음).
- 통신이 끊겼다 붙을 때의 재전송은 EVENT QoS가 보관하는 최근 20개까지만 됩니다.
- 시각이 다른 같은 이상(같은 상자를 두 번 찍음)을 한 건으로 묶기, 낮은 신뢰도 처리, 이상 종류 목록: AICV와 정할 항목입니다(IF-17).
- 안전 위협(넘어짐 등)을 이벤트로 남기기
