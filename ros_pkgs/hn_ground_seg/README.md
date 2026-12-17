# hn_ground_seg

2026-12-17 기준입니다. 실기 LiDAR 점군(`/lidar/points`)에서 지면을 빼고 장애물 점만 `/lidar/obstacle_points`로 내는 온라인 지면 분리 노드입니다. Nav2 local costmap의 obstacle layer([`hn_nav2_sim/config/nav2_params.yaml`](../hn_nav2_sim/config/nav2_params.yaml))가 이 토픽을 받습니다.

시뮬레이터에서는 [`policies/route_walk/sim_nav.py`](../../policies/route_walk/sim_nav.py)가 정답(지면 메시에 먼저 맞았는지)으로 `/lidar/obstacle_points`를 냅니다. 실기에는 정답이 없어서 지면을 빼는 단계가 없으면 costmap이 쓸 수 있는 장애물을 받지 못합니다. 이 패키지가 그 단계입니다.

알고리즘은 ROS 없는 numpy 모듈([`hn_ground_seg/core.py`](hn_ground_seg/core.py))이고, ROS 노드([`hn_ground_seg/node.py`](hn_ground_seg/node.py))는 메시지 변환과 TF만 다룹니다. 실기 데이터로는 아직 확인하지 않았습니다(아래 "확인하지 않은 것").

## 바탕으로 삼은 이전 정보

| 정보 | 출처 | 여기서 쓴 것 |
| --- | --- | --- |
| S-017 v2 지면: 칸마다 낮은 분위(8 %) 높이, grey opening으로 차·사람 깎기, 지면 위 0.16 m 안·경사 21° 미만이면 지면 | 브랜치 `origin/ai/s017-nav2-keepout`의 `tools/map/1124_pair360_v3/features.py`(`floor_model`, `cell_quantile`) | 칸 지면 높이 = 8 % 분위, 이웃 칸 허용 경사 21°. grey opening 대신 로봇 발밑에서 키우는 방식(아래) |
| S-009 지도 장애물: 지면 위 0.25~1.0 m | 같은 브랜치 `tools/map/1124_pair360_v3/s11_nav2.py` | 장애물 높이대의 위 끝 1.0 m |
| Notion S-017: 장애물 0.15~0.5 m, 3점 이상, 0.5 m 안 높이 차 0.2 m 초과 | 작업 지시에 옮겨 온 Notion 내용(원문은 확인하지 않음) | 장애물 높이대의 아래 끝 0.15 m, 칸마다 최소 장애물 점 수 |
| 시뮬레이터 출력 꼴: `mlx_lidar` frame, x·y·z FLOAT32, 높이로 거르지 않고 "지면이 아닌 점" 전부 | `policies/route_walk/sim_nav.py`, `nav_lidar.py`, `hn_nav2_sim/README.md` | 출력 frame·stamp·필드를 같게 함 |
| 인지 구조: Point Cloud Preprocessing → Ground Segmentation(Patchwork++) → Elevation Mapping | 프로젝트 지식 `HYPERNOVA_ARCHITECTURE.md` 2-3 | Patchwork++의 "로봇 둘레부터 바깥으로" 생각만 가져옴. Patchwork++ 자체는 쓰지 않음 |
| v1 LiDAR 장착: trunk 기준 xyz (0.16, 0, 0.10) m, pitch 15° 아래, 몸통 지면 위 약 0.30 m | `description/hn_v1_hyper/hypernova_hyper.urdf`(`front_lidar_joint`), `ros_pkgs/hn_robot_state/config/thresholds.yaml` | 합성 시험의 장착, `base_height_m`, 몸체 상자 |

## 알고리즘

scan 하나마다 다음을 합니다(`GroundSegmenter.segment`).

1. **거르기:** NaN, 센서 거리 0.3 m 미만·12 m 초과, trunk frame 몸체 상자(로봇 몸·다리) 안의 점을 뺍니다. `voxel_m`을 켜면 voxel마다 한 점으로 분류하고 같은 voxel의 점에 라벨을 나눠 줍니다(기본 끔).
2. **중력 정렬:** TF로 점을 `odom`(z가 연직 위)으로 옮기고, 원점을 trunk의 xy로 둡니다. 걷는 중 몸통이 pitch·roll로 기울어도 높이는 `odom`의 z로 잽니다.
3. **칸 지면 높이:** 로봇 중심 2D 격자(0.2 m 칸, 반폭 8 m = 81 × 81칸)에서 칸마다 z의 8 % 분위를 잽니다(S-017 v2와 같은 정의).
4. **로봇 발밑에서 키우기:** 로봇은 지면에 서 있으므로 trunk 둘레 0.5 m(Chebyshev) 칸의 지면을 `trunk z - base_height_m`으로 둡니다(그 칸에 잰 값이 0.15 m 안이면 잰 값). 그다음 Chebyshev 고리 순서로 바깥으로 갑니다. 칸의 높이가 안쪽 이웃 칸 지면과 `max_step_m + tan(max_slope_deg) × 칸 거리` 안이면 지면 칸입니다(기본 0.06 + 0.077 = 0.137 m, 대각 0.169 m). 아니면 안쪽 지면 높이를 이어받습니다. 그래서 8° 경사로(칸마다 0.028 m)는 지면이고, 0.3 m 연석 위 인도, 박스 윗면, 차 지붕은 지면이 아닙니다. 측정이 없는 칸(그림자)도 안쪽 지면을 이어받고, 건너는 칸 수만큼 허용 차가 커지되 `max_gap_tolerance_m`(0.25 m, 0.3 m 연석보다 작게)를 넘지 않습니다. S-017의 grey opening 대신 이 방식을 쓴 것은 scan 하나에서는 지면이 띄엄띄엄 보이고(그림자, 시야 120°), "로봇이 선 곳과 이어진 면"이 지면이라는 조건이 연석을 지면에서 빼 주기 때문입니다.
5. **점 라벨:** 칸 중심 지면 높이를 bilinear로 보간해 점마다 지면 위 높이(hag)를 잽니다.

| 라벨 | 조건 | 발행 |
| --- | --- | --- |
| `GROUND` | hag < `obstacle_min_height_m`(0.15 m). 지면 아래 점(구덩이, 반사)도 여기 | `/lidar/ground_points`(켰을 때) |
| `OBSTACLE` | 0.15 m ≤ hag ≤ `obstacle_max_height_m`(1.0 m) | `/lidar/obstacle_points` |
| `OVERHANG` | hag > 1.0 m(나뭇가지, 처마) | 안 냄 |
| `SPARSE` | 장애물 높이대지만 0.2 m 칸에 장애물 점이 `min_obstacle_points`(2)보다 적음(먼지, 잡음 한 점) | 안 냄 |
| `INVALID` | 1의 거르기에서 빠지거나 격자 밖 | 안 냄 |

시뮬레이터 정답은 높이와 상관없이 "지면이 아닌 점"을 모두 장애물로 냅니다. 시뮬레이터에는 로봇이 맞을 높이 위의 물체(수관 등)가 충돌체로 없어서 둘이 실제로 다른 경우는 드뭅니다. 실기에서는 머리 위 나뭇가지가 costmap을 막지 않도록 위 끝을 둡니다.

## 토픽과 frame

| 이름 | 타입·frame | 비고 |
| --- | --- | --- |
| `/lidar/points`(구독) | `sensor_msgs/PointCloud2`, header의 frame(실기 `mlx_lidar`) | x·y·z FLOAT32가 있으면 필드 순서·다른 필드(intensity 등)·`point_step`과 상관없이 읽음. QoS sensor data(best effort) |
| `/lidar/obstacle_points`(발행) | 입력과 같은 header(stamp, frame) | x·y·z FLOAT32, `point_step` 12, height 1(시뮬레이터 `sim_nav.py`와 같은 꼴). QoS reliable, depth 5 |
| `/lidar/ground_points`(발행) | 같음 | `publish_ground_points: true`일 때만, 디버그용 |
| TF | `odom` ← 센서 frame, `odom` ← `trunk`를 scan stamp에서 찾음 | `tf_timeout_s`(0.05 s)만큼 기다리고, 없으면 그 scan을 건너뜀(빈 점군을 내면 costmap이 장애물을 지우므로 내지 않음) |

- 출력이 입력과 같은 frame이라 costmap의 `sensor_frame: mlx_lidar`, 광선 지우기 원점이 시뮬레이터와 같습니다.
- `odom`의 z가 연직 위라고 가정합니다. LIO가 처음 자세를 중력에 맞추지 않으면(시작할 때 몸통이 기울어 있었으면) 높이가 기울어 멀리 갈수록 틀립니다. LIO 쪽에서 중력 정렬된 `odom`을 내는지 확인해야 합니다.
- LIO는 scan을 처리한 뒤에 그 시각의 TF를 냅니다. 기다리는 동안 TF를 받도록 점군 콜백은 따로의 callback group이고, 노드는 `MultiThreadedExecutor`(스레드 2개)로 돕니다.

## 파라미터

[`config/ground_seg.yaml`](config/ground_seg.yaml)에 단위·frame·하드웨어 리비전(v1 HYPER, ML-X)과 함께 있습니다. core 값은 `core.Params` 기본값과 같아야 합니다(`test/test_params.py`가 검사). 실기에서 먼저 맞출 값은 다음입니다.

- `base_height_m`(0.30 m): trunk 원점의 지면 위 높이. 실기 서기 높이로 맞춥니다.
- `obstacle_min_height_m`(0.15 m): 낮추면 낮은 턱도 막지만 ML-X 잡음이 장애물이 될 수 있습니다.
- `obstacle_max_height_m`(1.0 m): 로봇이 지나갈 수 있는 높이 위는 버립니다. v1 전체 높이에 여유를 더한 값으로 줄일 수 있습니다.
- `min_obstacle_points`(2): 실기 잡음에 맞춥니다. 시뮬레이터 점군(가로 2°)처럼 성긴 입력에는 1이 맞습니다.
- `self_box_min/max`: trunk frame 몸체 상자. 실기에서 다리에 맞은 점이 보이면 넓힙니다.

## 실행

```bash
# 빌드(hn:sim 컨테이너, 다른 패키지와 같이)
./docker/hn sim bash -c 'cd /workspace/hypernova && unset VIRTUAL_ENV && colcon build --base-paths ros_pkgs'

# 노드(실기: LiDAR 드라이버와 LIO가 /lidar/points와 TF odom → trunk → mlx_lidar를 낼 때)
ros2 launch hn_ground_seg ground_seg.launch.py
# 다른 설정 파일, bag 재생(시뮬레이션 시간)
ros2 launch hn_ground_seg ground_seg.launch.py params_file:=<yaml> use_sim_time:=true
# 지면 점도 보기(RViz에서 /lidar/ground_points)
ros2 run hn_ground_seg ground_seg --ros-args --params-file <yaml> -p publish_ground_points:=true
```

- 시뮬레이터(`NAV=1`)와 같이 돌리면 시뮬레이터도 `/lidar/obstacle_points`를 내므로 두 발행자가 겹칩니다. 시뮬레이터 점군으로 이 노드를 보려면 `-p obstacle_topic:=/lidar/obstacle_points_seg`처럼 다른 토픽으로 내고 비교합니다.
- 10 s마다 처리 시간(평균·최대)과 점 수를 로그로 냅니다(`stats_period_s`).

## 시험

```bash
# core·설정·점군 변환(ROS 없음, numpy·pytest·PyYAML)
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -p no:cacheprovider -q ros_pkgs/hn_ground_seg/test -s
# 노드 연기 시험까지(rclpy·tf2_ros가 있는 환경, 예: hn:sim 컨테이너)
./docker/hn sim bash -c 'cd /workspace/hypernova && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -p no:cacheprovider -q ros_pkgs/hn_ground_seg/test -s'
```

합성 scan([`test/synthetic.py`](test/synthetic.py))은 ML-X를 흉내 낸 광선(시야 120° × 35°, 기본 가로 301 × 세로 56)을 높이 함수 지형과 상자에 쏘고 거리 잡음 1 cm(표준편차)를 더합니다. 장착은 v1 URDF와 같습니다.

| 시험 | 확인하는 것 |
| --- | --- |
| 평지 + 박스 1 × 1 × 0.6 m(2~3 m 앞) | 박스의 지면 위 0.2 m 넘는 점 95 % 이상 장애물, 지면 점 중 장애물 0.1 % 이하 |
| 폭 0.2 m, 높이 1 m 기둥 뒤 | 그림자를 건너 키운 지면에서도 뒤쪽 지면은 모두 지면 |
| 몸통 pitch ±10°, roll ±10° | 위 박스 기준이 그대로 성립(TF로 중력 정렬) |
| 8° 경사로(앞 1.5 m에서 시작, 로봇이 경사로 위) | 장애물·SPARSE 0개 |
| 앞 2 m에 0.3 m 연석, 옆 1 m에 나란한 0.3 m 연석 | 연석 위 가까운 점 90 % 이상 장애물, 도로는 모두 지면 |
| 지면 위 2.5 m 나뭇가지(점을 직접 넣음) | 모두 `OVERHANG`, 다른 점의 라벨은 그대로 |
| 5 m 밖 점 5 %만 남긴 듬성한 지면 + 7 m 앞 외딴 잡음 한 점(0.5 m) | 듬성한 지면은 모두 지면, 잡음은 `SPARSE`(`min_obstacle_points: 1`이면 장애물) |
| odom 원점에서 멀고(150, −80, 30) m yaw 1 rad | float32 계산에서도 같은 결과 |
| 노드(rclpy) | 같은 header·x·y·z 12 B 출력, intensity가 든 입력, 50 ms 늦게 오는 `/tf`를 기다려 쓰고 끝내 없는 시각의 scan은 건너뜀 |

2026-12-17 결과: rclpy가 없는 시스템 Python 3.13.18(numpy 2.5.3)에서 23개 통과·1개 건너뜀(노드 시험), RoboStack ROS 2 Jazzy 환경(micromamba, Python 3.12.16, numpy 2.5.5)에서 25개 통과입니다. 같은 환경에서 `colcon build`와 `ros2 launch hn_ground_seg ground_seg.launch.py`로 노드가 뜨는 것까지 확인했습니다(입력 없이). Docker `hn:sim` 컨테이너에서는 돌리지 않았습니다.

## 처리 시간

2026-12-17, 클라우드 개발 컨테이너(Intel Xeon 2.30 GHz, vCPU 4개, Python 3.12.16, numpy 2.5.5)에서 단일 스레드로 50회 잰 값입니다. 장면은 평지 + 4 m 앞 0.3 m 연석 + 박스입니다.

| 입력 | 분류(`segment`) 중앙값 / p95 | 노드 경로(점군 읽기 + 분류 + 출력 메시지) 중앙값 / p95 |
| --- | --- | --- |
| 27,860점(ML-X 576 × 56에 가까운 광선) | 4.85 / 5.82 ms | 5.12 / 5.94 ms |
| 50,000점 | 5.76 / 6.16 ms | 6.07 / 7.24 ms |

pytest의 `test_timing_50k_points`는 같은 조건에서 중앙값 15 ms 미만을 검사합니다(이 PC에서 5.8~8.4 ms). Jetson Orin Nano(Cortex-A78AE)는 재지 않았습니다. 코어당 속도가 이 PC보다 느려 몇 배 길어질 수 있으므로, 실기에서 노드 로그의 처리 시간으로 확인해야 합니다. `voxel_m: 0.05`로 점 수를 줄여도 정렬 비용 때문에 5만 점에서는 빨라지지 않았습니다(5.98 ms).

## 확인하지 않은 것과 알려진 한계

- **실기 데이터, 실제 ML-X scan, Jetson 처리 시간은 확인하지 않았습니다.** 시험은 모두 합성 scan입니다. ML-X의 실제 잡음·반사·근거리 무효 점, 다리에 맞는 점, 비·먼지에서는 파라미터를 다시 맞춰야 합니다.
- **Nav2와 이어서 돌리지 않았습니다.** costmap obstacle layer가 이 출력으로 장애물을 표시하는지는 시뮬레이터나 bag으로 확인해야 합니다.
- **지워지지 않는 장애물:** obstacle layer는 장애물 점까지의 광선으로만 칸을 지웁니다. 지나간 사람처럼 사라진 장애물 뒤에 다른 장애물 점이 없으면 칸이 남을 수 있습니다(시뮬레이터 정답 점군도 같음). `/lidar/ground_points`를 지우기 전용(`marking: false`, `clearing: true`) 관측원으로 더하는 것을 Nav2 설정에서 검토할 수 있습니다.
- **음의 장애물(내려가는 계단, 도랑, 낭떠러지)은 막지 않습니다.** 지면 아래 점은 `GROUND`입니다.
- **0.15 m 안팎의 낮은 턱**은 이웃 칸 허용 차(0.137 m)와 장애물 아래 끝(0.15 m)이 가까워 결과가 흔들릴 수 있습니다. 0.3 m 연석은 시험으로 확인했습니다.
- **측정 없는 칸을 2 m 넘게 건넌 뒤의 경사로**는 허용 차 상한(0.25 m) 때문에 장애물로 볼 수 있습니다.
- **처음 지면(seed)은 trunk 높이에서 정합니다.** 로봇이 연석 위에 서 있거나 몸을 크게 낮추면 seed가 틀릴 수 있습니다.
- Patchwork++ backend는 넣지 않았습니다. 필요하면 `core.GroundSegmenter`와 같은 입출력으로 따로 붙입니다.
