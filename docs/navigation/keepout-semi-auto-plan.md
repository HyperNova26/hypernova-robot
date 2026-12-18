<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# 캠퍼스 배치용 Nav2 keepout mask 반자동 생성 계획

2026-12-17 기준의 **계획 문서**입니다. 아직 구현한 것은 없고, 수치 목표는 모두 **제안**입니다. 결정된 값이 아닙니다. 좌표는 모두 `pair360_map`(PAIR360 T1 원시 XYZ, m, Z 위쪽, [ADR-0006](../decisions/0006-pair360-map-frame.md), 상태 Proposed)입니다.

지도 원천(2026-12-18 확인): 현재 Nav2 지도와 keepout은 **map_v3**를 씁니다. map_v3는 2026-11-15 팀 핸드헬드 LiDAR 촬영 점군(`pc_v2`)을 우선하고, 핸드헬드가 덮지 못한 곳만 PAIR360 `pc_v1`로 채운 병합본입니다(`origin/ai/s017-nav2-keepout`의 `sim_scenes/pair360_v3/README.md`). frame 이름 `pair360_map`은 핸드헬드 촬영본을 PAIR360 좌표에 정합했기 때문에 남은 이름이고, PAIR360 원본만 쓴다는 뜻이 아닙니다. 이 계획의 기하 층(L1)은 **핸드헬드 촬영 점군을 1차 입력**으로 삼고, PAIR360은 핸드헬드가 비는 곳의 보조 입력으로만 씁니다. 배치 전 최종 지도도 핸드헬드(또는 로봇) 재촬영으로 만드는 것을 전제로 합니다.

사용자 요구: 지도 편집은 캠퍼스 배치마다 한 번만 하므로 **사람 작업 시간보다 정확도가 우선**입니다. 이 문서는 그 전제에서 사람이 하던 일을 어디까지 자동화하고, 어디에 사람 검토를 남길지 정리합니다.

## 1. 배경과 현재 상태

### 1.1 지금 있는 것

| 자료 | 위치 | 만드는 방법 |
| --- | --- | --- |
| 정적 지도 `map.png` | `origin/ai/s017-nav2-keepout`의 `sim_scenes/pair360_v3/nav2/` (PR #29, 병합되지 않고 닫힘) | 자동. 7단계 지면 위 0.25~1.0 m 점이 있는 0.1 m 칸 = 장애물 |
| `keepout_mask.png` | 같은 폴더 | **사실상 수작업.** S-009 그림(1200 × 1320 px)에 팀원이 도로를 하늘색으로 칠했고(0.4 m 여유 포함), `road_from_figure.py`가 색을 골라 지도 격자로 옮김 |
| `terrain_edits.json` | `sim_scenes/pair360_v3/decisions/` | 수작업. 연석 polyline, no-go polygon, `nogo_clear`(해제), 화단, 주차장 polygon, 범위 자르기, 나무 수정 |
| `route_review.json` | 같은 폴더 | 반자동. Claude가 주차 차량·이동 물체 후보 polygon을 내고 사람이 하나씩 검토 |
| `check_nav2_keepout.py` | `tools/map/1124_pair360_v3/` | 자동 검사. 기동 순서, keepout 100% 반영, 출발–목표 4-이웃 연결성 |
| `hn_nav2_sim` | 현재 브랜치 `ros_pkgs/hn_nav2_sim/` | filter server → costmap → map_server 순서 기동, 시작 시 keepout 검사 |
| `sim_nogo_mask.py` | 현재 브랜치 `tools/map/` | 시뮬레이터 이동 금지 hfield를 두 번째 static layer로 변환 |

S-017 데모 구역은 0.1 m 격자 1611 × 1616칸(약 161 × 162 m, 약 2.6 ha)이고, 그중 도로가 3,391 m²입니다.

### 1.2 수작업 지점과 위험

1. **색칠한 PNG가 정답 역할을 합니다.** `road_from_figure.py`는 그림 축을 `x −80..60 m = px 100..1141`, `y 220..80 m = px 72..1114`로 하드코딩합니다. 그림을 다른 크기로 다시 내보내면 조용히 어긋납니다. 칠한 경계의 정확도(붓 두께, 안티에일리어싱)도 기록되지 않습니다.
2. **기준이 문서마다 다릅니다.** Nav2 장애물은 "점 높이 0.25~1.0 m"이고, `terrain_edits.json`의 연석·화단 no-go는 Nav2 지도에 들어가지 않습니다(`sim_nogo_mask.py`가 시뮬레이터 쪽에서만 보완). 같은 연석이 시뮬레이터에서는 벽이고 Nav2에서는 빈 땅일 수 있습니다.
3. **주차 차량 약 25대가 장애물로 남아 있습니다.** 실제 배치 시점에는 다른 자리에 있을 수 있어, 지도 장애물인지 keepout인지 동적 장애물인지 정해야 합니다.
4. **정합 오차가 여유보다 큽니다.** `pc_v2`→`pc_v1` 국소 정합 오차가 구간에 따라 0.5~0.8 m인데, 마스크 여유는 0.4 m입니다. 지도상 경계가 실제보다 0.4 m 넘게 안쪽에 있으면 여유가 사라집니다.
5. **연결성 검사가 로봇 크기를 보지 않습니다.** 4-이웃 셀 연결만 봅니다. 폭 0.3 m 틈도 "연결"입니다.
6. **편집 이력이 흩어져 있습니다.** JSON 두 개, PNG 하나, 그림 하나에 나뉘어 있고, 형식·검토자·근거 필드가 서로 다릅니다.

## 2. 요구사항 (제안)

### 2.1 정확도 지표

정확도 우선이므로 **놓친 금지 구역(false negative)을 가장 비싼 오류**로 봅니다. 통행 가능한 곳을 막는 오류(false positive)는 경로가 끊기지 않는 한 허용합니다.

| 지표 | 정의 | 제안 목표 |
| --- | --- | --- |
| 치명 위험 recall | 현장 점검 목록의 치명 항목(계단, 0.15 m 이상 내리막 턱, 낙차, 수면, 차도) 중 keepout에 들어간 비율 | **100%** (한 건이라도 빠지면 배치 불가) |
| 금지 영역 면적 recall | 검토 기준(ground truth) 금지 면적 중 마스크가 막은 비율 | ≥ 99.5% |
| 경계 오차 | 마스크 경계와 실제 경계의 거리, 안전 쪽(통행 영역 안쪽)이 양수 | p95 ≥ 0(위험 쪽으로 넘지 않음), 위험 쪽 최대 0.1 m(1칸) |
| 통행 면적 precision | 마스크가 열어 둔 면적 중 실제로 통행 가능한 비율 | ≥ 99% |
| 순찰 경로 연결성 | 승인된 모든 waypoint 쌍이 로봇 footprint 기준으로 이어짐 | 100% |

"검토 기준"은 사람이 3D 단면과 현장 확인으로 확정한 GeoJSON 층입니다(4절). S-017 구역의 기존 수작업 결과를 첫 기준 데이터로 써서 자동 층의 recall을 잽니다.

### 2.2 여유(buffer) 계산

Nav2 costmap filter에는 inflation이 적용되지 않습니다. Keepout만 쓸 때는 Smac 등 계획기가 로봇 가장자리에서 keepout을 지키지 못할 수 있다고 Nav2 문서가 경고합니다([Keepout Filter Parameters](https://docs.nav2.org/configuration/packages/costmap-plugins/keepout_filter.html)). 그래서 여유는 **마스크 안에 직접** 넣습니다.

- 로봇 footprint(`hn_nav2_sim` 설정): 0.74 × 0.42 m, 반폭 0.21 m, 외접 반경 약 0.49 m.
- 여유 `b = e_map + e_loc + e_draw` 를 제안합니다.
  - `e_map`: 그 구역 지도 정합 오차 p95(구역별 값, 현재 0.5~0.8 m인 곳 있음)
  - `e_loc`: 실기 위치추정(Super-LIO + 사전 지도 정합) 오차 p95. **아직 측정값이 없습니다.**
  - `e_draw`: 경계 작성 오차(자동 1칸 0.1 m, 수작업 0.1~0.2 m)
- footprint 자체는 costmap 계획기의 footprint 검사에 맡기고, `b`는 경계 불확실성만 덮습니다.
- **제안 목표:** 배치 지도에서 `e_map ≤ 0.2 m`(p95), `b ≤ 0.4 m`. 정합 오차 0.5~0.8 m 구역은 여유를 키우는 대신 **재정합 또는 재촬영**을 먼저 합니다. 여유를 키우면 좁은 보도(1.5 m 안팎)가 막히기 때문입니다.
- 여유를 넣은 뒤 남는 통행 폭이 `로봇 폭 0.42 m + 2 × 0.1 m` 미만인 곳은 자동으로 "좁은 통로" 검토 항목이 됩니다.

### 2.3 운영 요구

- 입력 이미지 크기·해상도가 바뀌어도 결과가 같아야 합니다(하드코딩된 px 범위 금지).
- 모든 사람 편집은 좌표, 이유, 근거, 검토자, 날짜를 가진 **버전 관리되는 벡터**로 남깁니다.
- 같은 입력과 같은 편집 파일이면 같은 마스크가 나와야 합니다(재현성, 해시 기록).
- 모름(관측 없음) 칸은 keepout입니다.

## 3. 후보 방식 비교

사람 시간은 **10 ha(0.1 km²)당 추정**이며, S-017 구역 경험에서 거칠게 잡은 값입니다. 실제 값은 6절 1단계에서 S-017 구역으로 다시 잽니다. 캠퍼스 면적은 아직 정하지 않았습니다(7절 질문).

| 방식 | 내용 | 사람 시간 / 10 ha (추정) | 초기 구축 | 기대 정확도 | 주요 위험 |
| --- | --- | --- | --- | --- | --- |
| A. 완전 수작업 polygon | 상면도·단면을 보고 모든 경계를 직접 그림 | 25~40 h | 거의 없음 | 경계 0.1~0.3 m. 낮은 턱·낙차·평평한 화단은 사람 집중도에 따라 놓침 | 피로에 따른 누락, 사람마다 기준 다름, 검사할 근거 없음 |
| B. 기하 자동 + 수동 검토 | 점군에서 경사·턱·거칠기·연석·구멍을 자동 금지, 사람은 25 m 타일마다 확인·수정 | 10~16 h | 20~40 h | 기하 위험(턱, 계단, 낙차) recall 높음. 평평한 잔디·화단·차도 같은 **규칙성 금지**는 놓침 | 정합 오차·잡음 점이 가짜 턱을 만듦(오탐), 주차 차량 처리 |
| C. OSM prior + 기하 + 검토 | B에 OSM 건물·footway·차도·잔디(`landuse=grass`) polygon을 soft prior와 검토 신호로 추가 | 8~14 h | 30~50 h | B보다 규칙성 금지(차도, 잔디) recall 높음. OSM 위치 오차가 수 m라 **경계는 기하로만** 정함 | `pair360_map`↔WGS84 변환 필요, 캠퍼스 OSM 품질 미확인 |
| D. 의미 분할 + 기하 + 검토 | 파노라마·자체 카메라 영상의 sidewalk/road/grass/stairs 분할을 점군에 투영해 BEV 층 생성, 기하와 합침 | 6~12 h | 60~120 h | 평평한 잔디·화단 경계까지 자동 후보. 가장 높은 recall 기대 | 카메라–LiDAR 보정·투영 오차, 모델의 캠퍼스 일반화, 구축 시간 |

참고:

- B의 기하 층은 legged 로봇 traversability에서 널리 쓰는 elevation map 기반 경사·턱·거칠기 지표와 같은 계열입니다([traversability_estimation](https://github.com/leggedrobotics/traversability_estimation), [Elevation Mapping for Locomotion and Navigation using GPU](https://arxiv.org/pdf/2204.12876), [A Survey of Traversability Estimation for Mobile Robots](https://arxiv.org/pdf/2204.10883)). 우리는 온라인이 아니라 오프라인 정적 지도이므로 한 번 계산하고 사람이 검토합니다.
- 연석 검출은 LiDAR 점군의 높이 불연속을 쓰는 방법과 학습 방법이 있습니다([CurbNet](https://arxiv.org/html/2403.16794v3), [MathWorks curb detection 예제](https://www.mathworks.com/help/pointcloud/ug/curb-detection-in-lidar-point-cloud.html)). 기존 `terrain_edits.json`의 연석 측정(p50 0.26 m)은 단순 높이 불연속으로 충분히 잡히는 크기입니다.
- OSM 보행 태그는 [Guidelines for pedestrian navigation](https://wiki.openstreetmap.org/wiki/Guidelines_for_pedestrian_navigation)을 따릅니다. **캠퍼스 OSM 커버리지는 확인하지 못했습니다**(이 작업 환경에서 Overpass API 접속이 막혔습니다). 6절 0단계에서 확인합니다.
- PAIR360 데이터셋은 360° 파노라마와 함께 사전학습 모델로 만든 의미 분할 라벨을 제공한다고 밝힙니다([PAIR360 데이터셋 페이지](https://airlabkhu.github.io/PAIR-360-Dataset/)). 클래스 목록과 품질은 아직 보지 않았습니다. 모델을 새로 돌린다면 sidewalk·curb·terrain 클래스가 있는 Mapillary Vistas 계열 학습 모델(예: [Mask2Former](https://arxiv.org/pdf/2112.01527))이 후보입니다.

## 4. 추천안: C를 기본으로, D는 시험 후 추가

정확도 우선이므로 **사람 검토를 줄이지 않고, 자동화는 "놓치지 않게" 하는 데 씁니다.** 자동 층은 금지를 더하기만 하고, 금지를 푸는 것은 사람만 합니다. 의미 분할(D)은 S-017 구역에서 recall 이득이 확인될 때만 넣습니다. 이유는 다음과 같습니다.

- 기하 층(B)이 치명 위험 대부분(계단, 턱, 낙차)을 잡고, OSM(C)이 규칙성 금지(차도, 잔디, 건물)를 싸게 보탭니다.
- 의미 분할은 구축 비용이 크고, 투영 오차가 경계 정확도를 해칠 수 있습니다. 대신 **검토 신호**로만 써도 recall에는 기여합니다.

### 4.1 층 구성

| 층 | 종류 | 만드는 방법 | 마스크에서의 역할 |
| --- | --- | --- | --- |
| L0 범위 | 자동 + 사람 확인 | 관측이 있는 영역(지면 반사 밀도 기준) ∩ 사람이 정한 배치 범위 polygon | 범위 밖·관측 없음 = hard keepout |
| L1 기하 hard | 자동 | 0.1 m 지면 격자에서 경사 > θ, 국소 턱 > h, 거칠기 > r, 내리막 낙차, 지면 구멍, 0.25~1.0 m 정적 점 | hard keepout 후보 |
| L2 soft prior | 자동 | OSM(건물, 차도 `highway=service/residential` 등, `landuse=grass`, footway), 의미 분할 BEV(선택) | 비용 1~99 또는 검토 신호. hard로 직접 쓰지 않음 |
| L3 사람 검토 | 수동 | GeoJSON polygon/polyline: `nogo`, `release`, `soft`, `speed`, `dynamic_exclude`(주차 차량 등) | 최종 결정 |
| L4 여유 | 자동 | hard 결과를 구역별 `b`만큼 팽창 | 최종 hard keepout |

L1 임계값 제안(로봇 능력 확인 전 **가정값**): 턱 `h = 0.12 m`, 경사 `θ = 20°`(지형 팀 경로 최대 경사 13.5%≈7.7°보다 충분히 큼), 거칠기 0.05 m(1 m 창 표준편차). 보행팀의 정책 능력 시험 결과로 바꿉니다.

Nav2 KeepoutFilter는 mask 값 100을 금지로, 1~99를 "들어갈 수는 있으나 바람직하지 않은 가중 영역"으로 다룹니다([Navigating with Keepout Zones](https://docs.nav2.org/tutorials/docs/navigation2_with_keepout_filter.html)). 그래서 L2는 같은 마스크의 중간 값(`mode: scale`)으로 넣을 수 있습니다. 다만 hard와 soft를 한 파일에 섞으면 검사가 어려워지므로, **hard keepout 마스크와 soft 비용 마스크를 별도 filter 두 개로** 두는 안을 권합니다. 속도 제한 구역(예: 잔디 옆, 사람 많은 광장)은 [Speed Filter](https://docs.nav2.org/tutorials/docs/navigation2_with_speed_filter.html)로 분리합니다.

### 4.2 사람 편집은 GeoJSON으로

색칠 PNG와 흩어진 JSON 대신, 하나의 스키마를 가진 GeoJSON FeatureCollection을 씁니다. 좌표는 `pair360_map` m 값을 그대로 씁니다(GeoJSON 표준은 WGS84를 가정하므로 파일 머리에 `frame`을 명시하고, 도구는 이 값을 확인합니다).

```json
{
  "type": "FeatureCollection",
  "hn_frame": "pair360_map",
  "hn_schema": "keepout_edits/1",
  "features": [
    {
      "type": "Feature",
      "id": "ramp_south_curb",
      "properties": {
        "kind": "nogo",
        "class": "curb",
        "why": "경사로 남쪽 연석, 측정 턱 p50 0.26 m",
        "evidence": ["section:x=-3.5", "field:2027-01-xx"],
        "author": "<작성자>", "reviewer": "<검토자>", "reviewed": "2026-11-17",
        "critical": true
      },
      "geometry": {"type": "Polygon", "coordinates": [[[-9.6, 185.0], [-6.4, 184.8], [-6.5, 184.5], [-9.4, 184.7], [-9.6, 185.0]]]}
    }
  ]
}
```

- `kind`: `nogo`(금지 추가), `release`(자동 금지 해제), `soft`(비용 값 `cost` 1~99), `speed`(`percent`), `dynamic_exclude`(지도에서 빼고 실행 중 장애물로 맡김), `scope`.
- 연석처럼 선인 것은 `LineString` + `width_m`로 두고 래스터화 전에 버퍼합니다.
- 기존 `terrain_edits.json`, `route_review.json`, S-009 도로는 1단계에서 이 형식으로 옮기고, 옮긴 결과가 기존 마스크와 같은지 칸 단위로 비교합니다.
- 래스터화는 격자 원점·해상도·크기를 `map.yaml`에서 읽어 [shapely](https://shapely.readthedocs.io/)/[GDAL rasterize](https://gdal.org/en/stable/programs/gdal_vector_rasterize.html)로 합니다. 금지 polygon은 `ALL_TOUCHED`(걸친 칸 모두 금지), 해제 polygon은 칸 중심 포함만 해제해 보수적으로 만듭니다. 새 패키지가 필요하면 `uv add`로 추가합니다.

### 4.3 보수적 합침 규칙

```text
hard_raw = L0_out ∪ L1 ∪ L3.nogo
released = L3.release − (L0_out ∪ L3.nogo ∪ critical_L1)
hard     = dilate(hard_raw − released, b(x, y))   # 구역별 여유
soft     = max(L2 비용, L3.soft)                  # hard 칸에서는 무시
```

- 자동 층은 금지를 **더하기만** 합니다. 금지를 푸는 것은 `release` polygon뿐입니다.
- `release`는 범위 밖과 사람 `nogo`를 풀 수 없습니다. 치명 클래스(계단, 낙차) 자동 금지를 풀려면 검토자 2명이 필요합니다.
- `release`는 넓이 상한(제안 25 m²)을 두고, 넘으면 나눠서 각각 근거를 답니다. 큰 해제가 실수로 들어가는 것을 막습니다.
- L2가 "통행 불가"(차도, 건물, 잔디)라고 하는데 L1이 통행 가능으로 본 곳, 그리고 그 반대인 곳은 **불일치 지도**로 내서 검토 대기열 앞쪽에 둡니다. 이 불일치가 C·D의 가장 큰 가치입니다.

### 4.4 검토 UI와 작업 흐름

- **도구:** [QGIS](https://qgis.org/)를 주 편집기로 씁니다. `pair360_map`을 지리 좌표 없는 사용자 정의 평면 좌표계로 등록하고, 다음 층을 GeoTIFF(지오트랜스폼에 원점·해상도)로 올립니다: 높이 음영, 반사 강도 상면도, L1 각 지표, L2 prior, 불일치 지도, 현재 마스크. 편집 결과는 GeoJSON으로 저장합니다. 3D 단면은 기존처럼 CloudCompare 묶음으로 봅니다. RViz는 최종 costmap 확인용입니다.
- **대기열:** 범위를 25 m 타일로 나누고(기존 `route_review` 방식), 불일치·좁은 통로·정합 오차 큰 타일을 앞에 둡니다. **모든 타일을 한 번은 봅니다.** 타일마다 "확인 완료/수정함/현장 확인 필요"와 검토자를 기록합니다.
- **Claude 역할:** 기존처럼 후보 polygon과 이유를 제안할 수 있지만, 모든 항목은 사람이 확인하고 `reviewer`에 사람 이름을 적습니다.
- **변경 기록:** GeoJSON은 Git으로 관리하고(작은 텍스트), PR마다 생성 도구가 "새로 막힌 면적/새로 열린 면적" 차이 그림을 냅니다. 생성된 PNG는 커밋하지 않거나, 커밋하면 생성 명령·입력 해시를 같이 기록합니다.

### 4.5 검증

자동 검사(생성 때마다):

1. 스키마 검사: `hn_frame`, 필수 속성, polygon 유효성(자기 교차 없음).
2. 기존 `check_nav2_keepout.py` 검사(기동 순서, keepout 100% 반영).
3. **footprint 연결성:** 통행 칸을 로봇 외접 반경 0.49 m(또는 footprint 회전 고려)로 침식한 뒤 모든 승인 waypoint 쌍이 이어지는지 확인합니다. 지금의 4-이웃 셀 연결보다 엄격합니다.
4. **여유 대 오차:** 구역별 `e_map` 지도와 비교해, 실제 여유가 `b`보다 작은 경계가 없는지 확인합니다.
5. 회귀: S-017 구역 수작업 결과 대비 recall/precision과 경계 거리 분포를 매번 출력합니다.

현장 검증(배치 전 한 번, 큰 수정 뒤 다시):

1. **현장 도보 점검:** 2명이 태블릿에 마스크를 띄우고 경계를 걸으며 치명 위험 목록을 채웁니다. 각 항목은 사진과 위치를 남깁니다. 마스크에 없는 위험이 하나라도 나오면 L3에 넣고 1번으로 돌아갑니다.
2. **로봇 시험 주행:** 시뮬레이터(G-009)에서 순찰 경로를 먼저 돌리고, 실기는 저속·teleop 대기 상태로 경계 근처 구간을 주행합니다. 위치추정 로그로 `e_loc`을 실측해 `b`를 확정합니다. 물리 시험은 [안전 지침](../operations/safety.md)을 따릅니다.

## 5. 주차 차량과 기준 통일

- 주차 차량·이동 물체는 정적 지도 장애물에서 빼고(`dynamic_exclude`), 실행 중 obstacle layer에 맡기는 안을 권합니다. 단, 주차 구역 자체가 통행 금지라면 그 구역은 `nogo`로 막습니다. 어느 쪽인지는 캠퍼스 운영 규칙에 달렸습니다(7절).
- Nav2 정적 지도, keepout mask, 시뮬레이터 no-go(`sim_nogo_mask.py`)가 **같은 L1+L3**에서 나오게 합니다. 그래야 연석이 한쪽에서만 벽인 문제가 없어집니다.

## 6. 단계별 일정 (1~2명)

PoC(2026-12-30)에는 기존 S-017 마스크를 그대로 씁니다. 아래는 PoC 뒤 캠퍼스 배치용입니다. 기간은 1명 기준 대략이며, 2명이면 2·3단계를 나눠 병행합니다.

| 단계 | 기간 | 내용 | 완료 기준 |
| --- | --- | --- | --- |
| 0. 확인 | 1주 | 배치 캠퍼스·범위·면적 확정, 캠퍼스 OSM 커버리지 확인, `pair360_map`↔UTM 변환 후보(PAIR360 GPS 또는 제어점) 확인, 로봇 턱·경사 능력 확인 | 7절 질문 답, 임계값 표 |
| 1. 형식 이전 | 1~2주 | GeoJSON 스키마, 래스터화 도구, 기존 편집 3종 이전, `road_from_figure.py` 대체 | 이전 결과가 기존 마스크와 칸 단위로 같거나 차이를 설명 |
| 2. 기하 층 | 2주 | L1 지표와 임계값, 구역별 `e_map` 지도, footprint 연결성 검사 | S-017 구역 기하 위험 recall ≥ 99% (기존 수작업 대비) |
| 3. prior 층 | 1~2주 | OSM 변환·정렬, 불일치 지도, (선택) 의미 분할 시험 | 불일치 지도가 S-017 구역의 알려진 규칙성 금지를 모두 표시 |
| 4. 캠퍼스 검토 | 10 ha당 1~2주 | 타일 전수 검토, 재정합 필요 구역 처리 | 모든 타일 검토 기록, 자동 검사 PASS |
| 5. 현장 검증 | 1주 | 도보 점검, 시뮬레이터·실기 시험 주행, `b` 확정 | 치명 위험 recall 100%, 시험 경로 완주 |

의미 분할(D)을 넣을지는 3단계 끝에 S-017 구역 recall 차이로 정합니다. 이득이 없으면 넣지 않습니다.

## 7. 사용자에게 확인할 질문

1. **배치용 최종 지도를 핸드헬드 촬영만으로 다시 만들 계획입니까?** map_v3는 핸드헬드 우선이지만 빈 곳을 PAIR360으로 채웠고, 두 점군 사이 국소 정합 오차가 0.5~0.8 m인 곳이 있습니다. 배치 범위를 핸드헬드로 빠짐없이 다시 찍으면 이 오차가 없어져 keepout 여유를 줄일 수 있습니다.
2. 배치 범위와 면적은 얼마입니까? 순찰 경로만 덮는 띠(예: 경로 양옆 10 m)로 줄이면 검토 시간이 크게 줄어듭니다.
3. 로봇이 넘을 수 있는 턱 높이와 경사, 계단 사용 여부는 무엇입니까? L1 임계값이 여기에 달렸습니다.
4. 차도(캠퍼스 내 차량 도로)와 잔디는 hard keepout입니까, 비용만 높은 soft 영역입니까? 횡단보도만 허용합니까?
5. 주차 차량은 정적 장애물로 둡니까, 지도에서 빼고 실시간 장애물로 맡깁니까?
6. 정합 오차가 큰 구역은 재촬영할 수 있습니까? 아니면 여유를 키워 통로가 좁아지는 것을 받아들입니까?
7. 제안한 목표 수치(치명 위험 recall 100%, 경계 위험 쪽 최대 0.1 m, `e_map ≤ 0.2 m`)를 받아들입니까?
8. 외부 OSM 데이터(ODbL)를 파생 지도에 쓰는 것에 문제가 없습니까? PAIR360도 ODbL이라 공유 조건은 같습니다.

## 참고 자료

- Nav2: [Navigating with Keepout Zones](https://docs.nav2.org/tutorials/docs/navigation2_with_keepout_filter.html), [Keepout Filter Parameters](https://docs.nav2.org/configuration/packages/costmap-plugins/keepout_filter.html), [Speed Filter 튜토리얼](https://docs.nav2.org/tutorials/docs/navigation2_with_speed_filter.html), [Binary Filter 소개](https://discourse.openrobotics.org/t/nav2-new-binary-costmap-filter/27697)
- Traversability: [traversability_estimation](https://github.com/leggedrobotics/traversability_estimation), [elevation_mapping_cupy 논문](https://arxiv.org/pdf/2204.12876), [Traversability 조사 논문](https://arxiv.org/pdf/2204.10883), [TRIP](https://arxiv.org/html/2411.17134v1)
- 연석: [CurbNet](https://arxiv.org/html/2403.16794v3), [MathWorks 예제](https://www.mathworks.com/help/pointcloud/ug/curb-detection-in-lidar-point-cloud.html)
- 의미 분할: [Mask2Former](https://arxiv.org/pdf/2112.01527), [PAIR360 데이터셋](https://airlabkhu.github.io/PAIR-360-Dataset/)
- OSM: [Guidelines for pedestrian navigation](https://wiki.openstreetmap.org/wiki/Guidelines_for_pedestrian_navigation)
- 벡터→래스터: [GDAL vector rasterize](https://gdal.org/en/stable/programs/gdal_vector_rasterize.html), [gdal_rasterize](https://gdal.org/gdal_rasterize.html), [shapely](https://shapely.readthedocs.io/)
