# hn_map

2026-12-23 기준 **뼈대**입니다. 지도관리 노드로, AICV가 만든 지도 폴더를 등록하고 지금 쓰는 지도의 ID와 버전을 알립니다(IF-13, IF-14, IF-24).

## 주고받는 것

토픽, 타입, QoS는 [SW 인터페이스 계약](../../docs/interfaces/sw-contract.md)을 따릅니다.

| 방향 | 이름 | 타입 | 상대 |
| --- | --- | --- | --- |
| 받기 (서비스) | `/ai/map/register` | `RegisterMap` | AICV (확인 전) |
| 내기 | `/sw/map/info` | `MapInfo` (STATE) | 관제 앱, 임무경로관리 |

2D 격자 지도(`/map`)는 Nav2 map server가 냅니다. 지도관리는 `/map`을 내지 않습니다.

## 지금 하는 일

- 지도 폴더가 있고 그 안에 Nav2용 `map.yaml`이 있으면 등록합니다. 없으면 `MAP_PACKAGE_INVALID`로 거절하고 쓰던 지도를 유지합니다.
- 지도 ID는 폴더 이름, 버전은 `map.yaml` 내용의 sha256 앞 12자리입니다. 내용이 바뀌면 버전이 바뀝니다.
- 파라미터 `initial_map_dir`를 주면 시작할 때 그 폴더를 등록합니다. `frame_id` 기본값은 `pair360_map`(ADR-0006 Proposed)입니다.

## 아직 안 하는 것

- 지도 패키지 형식(manifest, IF-24)은 AICV가 정하지 않아서 `map.yaml`만 봅니다. 형식이 정해지면 ID·버전·금지 구역·점검 대상을 manifest에서 읽습니다.
- `MapInfo`의 `image_url`, `no_go_zones`, `target_ids`, `target_positions`는 비어 있습니다.
- TF(좌표 변환)는 내지 않습니다. 지도 → 로봇 위치 TF는 AICV 위치추정이 내고, `odom` TF를 누가 낼지는 미정입니다(계약 "정하지 않은 것").

## 실행과 시험

```bash
colcon build --base-paths ros_pkgs --packages-up-to hn_map
source install/setup.bash
ros2 launch hn_map map.launch.py                       # 시작 지도: /data/nav2_v3
ros2 launch hn_map map.launch.py map_dir:=<지도 폴더> use_sim_time:=true
python3 -m pytest ros_pkgs/hn_map/test   # 검사 로직만, ROS 없이
```
