# 지도 v4 (팀 핸드헬드 LiDAR 단독)

2026-12-18 기준입니다. 지도 v4(`map_v4`, 지형 `mesh_v4`, Nav2 `nav2_v4`)는 **팀이 핸드헬드 LiDAR로 찍은 점군(`pc_v2`) 하나만으로** 만듭니다. 지도 v3까지 빈 곳을 채우던 PAIR360 점군(`pc_v1`, 2023)은 쓰지 않습니다. 좌표계는 v3와 같은 `pair360_map`(m, z 위쪽, [ADR-0006](../../docs/decisions/0006-pair360-map-frame.md))이라 S-009 도로 마스크, 경로, Super-LIO 정합을 그대로 씁니다.

**상태: 실제 점군으로는 아직 만들지 않았습니다.** 이 폴더에는 사람이 정한 입력(`decisions/`)과 이 문서만 있습니다. `nav2/`, `routes.yaml`, `checksums.json`은 [만드는 방법](#만드는-방법)을 실행하면 생깁니다.

## 입력

| 항목 | 값 |
| --- | --- |
| 점군 | `raw/pc_v2_20261115.pcd`. 팀 FAST-LIO 촬영본(2026-11-15), 2,119,206점. 팀 Drive `14. AI Team/data/raw/` |
| SHA-256 | `9b289e14f1b604e10031233f318e4cfbb4b787457c21fdde81a693fe97fecf42` |
| 좌표 변환 | [`decisions/pc_v2_to_map.json`](decisions/pc_v2_to_map.json)의 4×4 강체 변환 `pc_v2_to_map`(`p_map = R p + t`, yaw 101.648°, pitch 0.573°, roll 2.059°, t = (−48.303, 119.779, 1.305) m) |
| pc_v2 범위 | 11,118 m²(0.5 m 칸에 정적 점 4개 이상, 2026-11-24 v3 실행 값) |
| Go2 모델 | `models/unitree_go2/go2.xml`([MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)), 9단계 기립 확인용 |

좌표 변환은 v3 3단계(`tools/map/1124_pair360_v3/s03_register.py`)가 `pc_v2`를 `pc_v1`에 맞춰 구한 값입니다. v3 manifest(팀 Drive `14. AI Team/data/map_v3/manifest.json`)에 적힌 값을 그대로 옮겼습니다. v3는 `pc_v2`에 이 강체 변환만 적용했고, 4단계 국소 보정은 `pc_v1`을 `pc_v2`에 맞춰 휘게 했을 뿐 `pc_v2`는 움직이지 않았습니다. 그래서 v4의 `pc_v2` 점 좌표는 v3의 `pc_v2` 점 좌표와 같습니다. 3단계는 입력 파일의 SHA-256이 위 값과 다르면 멈춥니다. 다른 촬영본을 쓰려면 정합을 새로 해야 합니다.

## v3와 달라진 점

| 항목 | v3 | v4 |
| --- | --- | --- |
| 점군 | `pc_v2` 우선, 빈 곳은 `pc_v1` | `pc_v2`만 |
| 3단계 정합 | `pc_v2` → `pc_v1` ICP | 기록된 v3 변환을 그대로 씀 |
| 4단계 국소 보정, 5단계 변화 검출 | 실행 | 건너뜀(두 번째 촬영본이 없음) |
| 7단계 지도 범위(scope) | 두 점군의 점, 100 m² 미만 구멍은 채움 | `pc_v2` 점이 있는 칸(닫힘 1 m) 한 칸 안만(`limit_to_coverage`), 구멍 채움 4 m² 미만 |
| `pc_v2`/`pc_v1` 경계 다듬기 | 실행 | 경계가 없어 건너뜀 |
| Nav2 격자 | 1611 × 1616칸, 원점 (−82.55, 63.45) | v4 범위에 맞춘 다른 크기·원점. 읽는 쪽은 `map.yaml`의 원점을 써야 합니다 |
| S-009 도로 마스크 | v3 격자 그대로 | 같은 그림을 [`decisions/road_s009.yaml`](decisions/road_s009.yaml)의 원점으로 v4 격자에 옮김. 그림 밖은 도로가 아님 |

핸드헬드 점군이 없는 곳은 지도 범위 밖이 됩니다. Nav2 `map.png`에서는 모름(205), `keepout_mask.png`에서는 통행 불가(0)이고, MuJoCo 장면에서는 v3와 같이 가장자리 이동 금지 벽과 1 m 낮춘 지면입니다.

## 사람이 정한 입력(`decisions/`)

| 파일 | v4에서 |
| --- | --- |
| `pc_v2_to_map.json` | 새 파일. 위 좌표 변환과 출처 |
| `route_review.json` | v3의 45개 항목을 모두 씀(출처가 `pc_v2` 5개, `any` 40개, `pc_v1`만인 항목 없음) |
| `demo_route.json` | 그대로(같은 좌표계) |
| `terrain_edits.json` | v3 값에 지도 범위 설정 두 개만 바꿈(`limit_to_coverage`, `fill_holes_below_m2`) |
| `road_s009.png`, `road_s009.yaml` | v3 `nav2/road_s009.png`의 복사본(SHA-256 `a40f73d3…c424d9888d`)과 그 격자 원점 |

`pc_v1`에 기대는 편집은 다음과 같습니다. 모두 그대로 두었고 이유는 `terrain_edits.json`의 `map_v4`에 적었습니다.

- 범위 자르기 `west_of_pc_v1_crop`: `pc_v1` 크롭 경계(x −81.4)에 그린 선입니다. 서쪽 경계를 v3와 맞추려고 남겼습니다.
- 이동 금지 `straight_road_west_planting_strip`: 관목은 `pc_v1`에만 보였지만 영역은 `pc_v2`(화단 면과 줄기)를 보고 그렸습니다. `pc_v1`이 없으니 더 필요합니다.
- 주차장 화단 `curb_rims`: `pc_v1`이 주차장 일부를 채운 v3 위에서 그렸습니다. v4 범위 밖 칸은 8단계가 자동으로 뺍니다.
- `tools/map/1109_pair360_v1/continuous_ground_20261109_v9.json`(`pc_v1` 차량 다각형, 지면 v1)은 읽지 않습니다.

## 결과 배치

| 위치 | 내용 |
| --- | --- |
| `<데이터>/map_v4/cloud/` | `map_v4.pcd`(+ `_ground`, `_obstacle`, `_removed_dynamic`), `manifest.json` |
| `<데이터>/map_v4/mujoco/` | `scene.xml`, `hfields/`, `trees.json`, `manifest.json`, `verification.json`(9단계) |
| `<데이터>/map_v4/derived/` | [`hfield_scene_import.py`](../../tools/map/hfield_scene_import.py) 결과(경로 둘레 30 m Isaac 메시, `ground_grid.npz`), `nav2_sim_nogo/`([`sim_nogo_mask.py`](../../tools/map/sim_nogo_mask.py)) |
| `<데이터>/map_v4/derived_full/` | 같은 도구 `--margin 1000`(지도 전체) |
| `<데이터>/map_v4_build/` | 파이프라인 원래 결과(중간 파일, PLY, Nav2 `manifest.json`·`preview.png`) |
| `nav2/` | `map.{yaml,png}`, `keepout_mask.{yaml,png}`, `nav2_params.example.yaml`, `preview.png` |
| `routes.yaml` | `hfield_scene_import.py --route-yaml`이 만든 경로. 손으로 고치지 않습니다 |
| `checksums.json` | 모든 결과의 SHA-256, 입력, 실행 명령, 커밋, 요약 수치(범위·걷는 면적·9단계 결과) |

`<데이터>`는 호스트 `~/hypernova-data`, 컨테이너 `/data`입니다. 점군과 메시는 Git에 넣지 않습니다.

## 만드는 방법

WSL Ubuntu 24.04, 팀 Docker 기준입니다. 결과 폴더(`<데이터>/map_v4`, `<데이터>/map_v4_build`, 이 폴더의 `nav2/`, `routes.yaml`, `checksums.json`)가 이미 있으면 거부합니다.

```bash
# 1. 입력 놓기(호스트). pc_v2는 팀 Drive 14. AI Team/data/raw/에서 받습니다.
mkdir -p ~/hypernova-data/map_inputs/raw ~/hypernova-data/map_inputs/models
cp <Drive에서 받은 pc_v2_20261115.pcd> ~/hypernova-data/map_inputs/raw/
sha256sum ~/hypernova-data/map_inputs/raw/pc_v2_20261115.pcd   # 9b289e14…7fecf42
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie /tmp/mujoco_menagerie
cp -r /tmp/mujoco_menagerie/unitree_go2 ~/hypernova-data/map_inputs/models/

# 2. 지도·지형·Nav2 만들기와 배치(sim 컨테이너, 저장소 최상위에서)
./docker/hn sim /workspace/hypernova/tools/map/1218_map_v4/build_map_v4.sh \
  --robot-usd v0=/data/usd/hn_v0_go2/hypernova_go2_1/hypernova_go2.usda \
  --robot-usd v1=/data/usd/hn_v1_hyper/hypernova_hyper/hypernova_hyper.usda

# 3. Nav2 비용지도에서 금지 구역과 출발-목표 연결 확인(ros 컨테이너, 처음 한 번 Nav2 설치)
./docker/hn ros bash -lc 'sudo apt-get update && sudo apt-get install -y ros-jazzy-nav2-map-server ros-jazzy-nav2-costmap-2d ros-jazzy-nav2-lifecycle-manager'
./docker/hn ros /workspace/hypernova/tools/map/1124_pair360_v3/check_nav2_keepout.sh /workspace/hypernova/sim_scenes/map_v4/nav2
```

- `--robot-usd`는 Isaac Sim 장면에 넣을 로봇입니다. 없으면 빼도 됩니다.
- 파이프라인이 끝난 뒤 배치 단계에서 실패했다면 `--reuse-build`로 파이프라인을 다시 돌리지 않고 이어서 합니다(`<데이터>/map_v4`는 먼저 지웁니다).
- Go2 모델 없이 시험할 때는 `--skip-verify`로 9단계를 뺍니다. 이때 `checksums.json`에 `s09_skipped: true`가 남습니다.
- 파이프라인만 돌릴 때는 `tools/map/1124_pair360_v3/build_pair360_v3.sh --map-version map_v4 --sources pc_v2 --data <입력> --out <결과>`입니다.

## 확인한 것

2026-12-18, 개발 컨테이너(호스트 Python 3.12, `uv` 환경, MuJoCo 3.12.0)에서 합성 점군으로만 확인했습니다.

- `tests/map/test_map_v4_pipeline.py`: 40 × 40 m 합성 `pc_v2`(도로, 연석, 상자, 나무, 점이 없는 8 × 8 m 구멍)를 v3 변환의 역변환으로 원래 좌표계에 써서 넣고, 1~8·11단계와 배치 전체를 돌립니다. 지도 점이 기록된 변환으로만 놓이는지, 구멍과 범위 밖이 Nav2에서 모름·통행 불가인지, 상자가 장애물인지, 도로가 빈 칸인지 확인합니다. 9단계(Go2)는 빼고 돌립니다.
- v3 기본 동작: 같은 합성 입력(두 점군)으로 바꾸기 전 코드와 바꾼 코드의 1~8·11단계 결과 45개 파일의 SHA-256이 모두 같았습니다. 바꾸기 전 코드는 지도 격자 밖에 있는 연석에서 멈춰서, 그 한 줄만 같게 고친 뒤 비교했습니다.

## 확인하지 못한 것

- 실제 `pc_v2`로 v4를 만들지 않았습니다. 지도 범위, 걷는 면적, 9단계(Go2 기립), Nav2 검사 결과는 아직 없습니다.
- `pc_v2`가 데모 구역 전체(특히 주차장 서쪽과 북쪽)를 덮는지는 실제 결과의 `nav2/preview.png`와 `checksums.json`의 범위로 확인해야 합니다. 덮지 않는 곳은 통행 불가가 됩니다.
- 핸드헬드 촬영의 가려진 곳(차 뒤, 나무 뒤)이 4 m²보다 크면 범위 밖으로 빠집니다. 도로 위에 그런 구멍이 생기면 경로가 끊길 수 있습니다.
- 정합 오차는 v3 3단계 값(보류 타일 기준)을 그대로 물려받습니다. v4에서 다시 재지 않았습니다.
- 시뮬레이터 보행, Nav2 경로 계획, 실기 주행은 확인하지 않았습니다.

## 출처와 라이선스

점군은 팀 촬영본만 써서 PAIR360 점은 들어가지 않습니다. 다만 좌표계 정의(`pc_v1` 원시 XYZ)와 S-009 도로 마스크, 일부 사람 편집은 PAIR360 파생인 v3를 보고 만들었습니다. 이 차이가 데이터 라이선스(PAIR360 ODbL 1.0)에 주는 영향은 판단하지 않았습니다. 도구와 설정 파일은 Apache-2.0, 이 문서와 `decisions/`의 JSON은 CC BY 4.0입니다.
