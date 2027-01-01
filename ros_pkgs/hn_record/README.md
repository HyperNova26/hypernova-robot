# hn_record

2027-01-01 기준 **뼈대**입니다. 실행 환경·기록 관리 중 **기록**만 먼저 만든 노드로, 순찰마다 점검 결과와 이상 알림을 파일로 저장하고 관제 앱이 물어보면 찾아서 답합니다.

- 임무 하나가 JSON 파일 하나입니다. 노드를 껐다 켜도 남습니다.
- 같은 이상 알림이 다시 와도 한 건이고, 점검 완료를 도착 미확인으로 되돌리지 않습니다 (R-18).
- 어디서 한 임무인지(`MOCK`, `SIM`, `REAL`) 같이 저장합니다 (R-20).

## 주고받는 것

토픽, 타입, QoS는 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)을 따릅니다.

| 방향 | 이름 | 타입 | 상대 |
| --- | --- | --- | --- |
| 받기 | `/sw/inspection/target_result` | `TargetResult` | 이벤트점검관리 |
| 받기 | `/sw/event/stream` | `Event` | 이벤트점검관리 |
| 받기 | `/sw/mission/status` | `MissionStatus` | 임무경로관리 |
| 받기 (서비스) | `/sw/record/query` | `QueryRecord` | 관제 앱 |

없는 임무를 물으면 `found = false`, `end_reason.code = RECORD_NOT_FOUND`로 답합니다(`QueryRecord`에 실패 사유 칸이 따로 없어서 `end_reason`을 씁니다).

## 파라미터

| 이름 | 기본값 | 뜻 |
| --- | --- | --- |
| `record_dir` | `~/hypernova-data/records` | 기록 폴더 |
| `run_target` | `MOCK` | 실행 대상. `MOCK`, `SIM`, `REAL` |

## 실행과 시험

```bash
colcon build --base-paths ros_pkgs --packages-up-to hn_record
source install/setup.bash
ros2 launch hn_record test_alone.launch.py
python3 -m pytest ros_pkgs/hn_record/test   # 저장 로직만, ROS 없이
```

`test_alone.launch.py`는 지어낸 순찰 한 번을 보내고 조회한 답이 맞는지 출력합니다. 시험 기록은 `/tmp/hn_record_test`에 남습니다. 실제 로봇이 연결된 곳에서는 켜지 않습니다.

## 아직 안 하는 것

- 실제 궤적, 관절 명령·피드백, 모드 변경, 코드·지도·설정 버전 기록 (R-19). 저장 형식과 위치를 먼저 정해야 합니다.
- 큰 데이터를 받는 주소(`record_url`). 지금은 빈 문자열입니다.
- 오래된 기록 정리, 기록이 빠졌을 때의 처리(IF-25)
- 여러 노드를 한 번에 켜는 launch, 관제 앱 연결 감시
