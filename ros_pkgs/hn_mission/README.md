# hn_mission

2026-12-29 기준 **뼈대**입니다. 임무·경로 관리 노드로, 관제 앱이 그린 경로를 받고 운영자 승인을 거쳐 임무로 만들며, 출발 전에 배터리로 임무를 끝낼 수 있는지 판단합니다(IF-01, R-04·05·15·16).

## 주고받는 것

토픽, 타입, QoS는 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)을 따릅니다.

| 방향 | 이름 | 타입 | 상대 |
| --- | --- | --- | --- |
| 받기 (서비스) | `/sw/mission/submit_route` | `SubmitRoute` | 관제 앱 |
| 받기 (서비스) | `/sw/mission/approve_route` | `ApproveRoute` | 관제 앱 |
| 받기 | `/sw/map/info` | `MapInfo` | 지도관리 |
| 받기 | `/sw/state/robot` | `RobotState` | 로봇상태관리 |
| 내기 | `/sw/mission/status` | `MissionStatus` (STATE, 변경 시 + 2 Hz) | 관제 앱, 제어권명령관리 |

## 지금 하는 일

| 요청·상황 | 동작 |
| --- | --- |
| 경로 제출 | 경유점이 없으면 `MISSION_ROUTE_UNREACHABLE`, 경로의 지도 ID·버전이 지금 지도와 다르면 `MISSION_MAP_MISMATCH`로 거절. 통과하면 승인 대기 |
| 경로 승인 | 제출 안 한 경로는 `MISSION_ROUTE_NOT_APPROVED`, revision이 최신이 아니면 `MISSION_REVISION_MISMATCH`로 거절(R-05). 통과하면 임무 ID(`<route_id>-r<revision>`) |
| 같은 `request_id`가 다시 옴 | 처음 응답을 그대로 돌려줌(R-16) |
| 승인된 임무가 있음 | 2 Hz로 출발 전 배터리 판단(R-15). 부족하거나 배터리·위치를 모르면 `MissionStatus.reason.code = MISSION_BATTERY_INSUFFICIENT` |

배터리 판단: 필요한 배터리 = 평균 분당 소모량 × (지금 위치 → 경유점 → 지금 위치의 직선 거리 ÷ 계획 속도) + 여유분 10 %p. 남은 배터리(`RobotState.battery_ratio`)가 그보다 적으면 출발할 수 없습니다. 값은 `config/mission.yaml`에 있고 모두 임시값입니다.

## 아직 안 하는 것

- 임무 실행: 제어권에 `ExecuteMission` 요청, Nav2로 경유점 보내기, 진행률·방문 경유점 갱신, 경유점 도착 알림(`/sw/mission/waypoint_event`)
- 경로 보정(IF-15): 받은 경로를 그대로 씁니다
- 배터리 거리를 직선으로 계산합니다(실제 Nav2 경로보다 짧음)
- 제어권이 `MissionStatus.reason`을 보고 Auto 시작을 거부하는 방식은 제어권 쪽과 확인 전입니다

## 실행과 시험

```bash
colcon build --base-paths ros_pkgs --packages-up-to hn_mission
source install/setup.bash
ros2 launch hn_mission mission.launch.py               # 설정: config/mission.yaml
python3 -m pytest ros_pkgs/hn_mission/test   # 판단 로직만, ROS 없이
```
