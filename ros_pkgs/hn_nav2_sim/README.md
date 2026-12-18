# hn_nav2_sim

2026-11-30 기준입니다. 시뮬레이터와 Nav2(ROS 2 Jazzy)를 이어 waypoint 주행을 시뮬레이터 안에서 돌리는 launch와 설정입니다(G-009). 시뮬레이터 쪽 연결(`/cmd_vel` → 정책 명령, odometry·TF·LiDAR 점군 발행)은 [`policies/route_walk/sim_nav.py`](../../policies/route_walk/sim_nav.py)가 하고, `tools/demo/run_route_nav2.sh`(= `run_route.sh`의 `NAV=1` + 기본 박스)로 켭니다.

## 지도 버전 고르기 (2026-12-18)

지도는 [`sim_scenes/maps.json`](../../sim_scenes/maps.json)(지도 목록)에서 이름으로 고릅니다. 버전을 바꿀 때 코드를 고치지 않습니다.

- Nav2: `ros2 launch hn_nav2_sim sim_nav2.launch.py map:=v3` (기본 `map:=latest`). `map_dir:=`, `sim_nogo_yaml:=`을 주면 목록보다 우선합니다.
- 시뮬레이터: `MAP=v3 ./tools/demo/run_route_nav2.sh isaaclab` (기본 `MAP=latest`). Nav2와 같은 이름을 줍니다.
- `latest`는 2026-12-18 기준 **v4**(핸드헬드 단독, [`sim_scenes/map_v4/`](../../sim_scenes/map_v4/README.md))입니다. v4 데이터를 아직 만들지 않았으면 launch가 없는 파일과 만드는 방법을 알리고 멈춥니다. 그동안은 `map:=v3`, `MAP=v3`을 씁니다.
- 새 버전은 `maps.json`에 항목을 하나 넣고 `latest`를 바꾸면 됩니다. 목록 보기: `python3 tools/map/maps.py list`.

## 준비 (처음 한 번)

`hn:sim` 컨테이너(Nav2가 든 이미지, 태그 2026.11.1 이상)에서 실행합니다. 데이터는 Git 밖(컨테이너 `/data`)에 만듭니다.

- **v4**: `tools/map/1218_map_v4/build_map_v4.sh` 한 번으로 지형(`derived`, `derived_full`), 이동 금지 층, Nav2 지도(`sim_scenes/map_v4/nav2/`)가 모두 생깁니다. [`sim_scenes/map_v4/README.md`](../../sim_scenes/map_v4/README.md)를 봅니다.
- **v3**: Nav2 지도·금지 구역은 이제 저장소의 [`sim_scenes/pair360_v3/nav2/`](../../sim_scenes/pair360_v3/nav2/README.md)에 있습니다(PR #29 브랜치 `f9f7686`에서 가져옴). 예전처럼 `/data/nav2_v3`으로 꺼낼 필요가 없습니다. 지형과 이동 금지 층은 아래처럼 만듭니다.

```bash
# 1) Isaac용 지형 메시를 지도 전체로(NAV=1이 씀. 기본 메시는 경로 A 둘레 30 m라 S-009 출발점이 밖)
./docker/hn sim /opt/hn-venv/bin/python /workspace/hypernova/tools/map/hfield_scene_import.py \
  --scene /data/pair360_map_v3/src/PAIR360-Go2-mesh_v3/scene/scene.xml --out /data/pair360_map_v3/derived_full --margin 1000 \
  --robot-usd v1=/data/usd/hn_v1_hyper/hypernova_hyper_1/hypernova_hyper.usda
# 2) 시뮬레이터 이동 금지 층(아래 "시뮬레이터 이동 금지 층")
./docker/hn sim /opt/hn-venv/bin/python /workspace/hypernova/tools/map/sim_nogo_mask.py \
  --grid /data/pair360_map_v3/derived/ground_grid.npz --out /data/pair360_map_v3/derived/nav2_sim_nogo
```

`--robot-usd`는 Isaac Lab이 v1 URDF를 변환한 폴더입니다. URDF가 바뀌면 Isaac Lab이 번호를 붙인 새 폴더를 만드니 가장 최근 것을 줍니다.

## 실행

ROS 패키지를 빌드합니다.

```bash
./docker/hn sim bash -c 'cd /workspace/hypernova && unset VIRTUAL_ENV && colcon build --base-paths ros_pkgs'
```

컨테이너의 기본 작업 폴더는 `/workspace/isaaclab`이라서 `cd /workspace/hypernova`가 필요합니다. 그래야 결과가 셸이 자동으로 source하는 `/workspace/hypernova/install`에 생깁니다.

```bash
# T1: 시뮬레이터. 로봇은 v1, 출발점은 S-009 데모 출발점(-48.46, 119.61), 동쪽 6 m 경로 위에 박스(0.6 x 0.6 x 0.8 m, 충돌 있음)
./tools/demo/run_route_nav2.sh isaaclab          # 또는 mujoco, isaacsim
# 박스 없이: BOXES=none, 다른 박스: BOXES="x,y,sx,sy,sz[,yaw_deg];..."
BOXES="-40,121,0.6,0.6,0.8" ./tools/demo/run_route_nav2.sh mujoco

# T2: Nav2와 RViz(T1에서 로봇이 선 뒤). 창이 없는 곳에서는 rviz:=false
./docker/hn sim ros2 launch hn_nav2_sim sim_nav2.launch.py

# T3: 목표(S-009 데모 목표). RViz의 '2D Goal Pose'로 줘도 됩니다
./docker/hn sim ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: pair360_map}, pose: {position: {x: 21.9, y: 184.4}, orientation: {w: 1.0}}}}"
```

- T2는 지도와 금지 구역을 `map:=`(기본 `latest`)가 가리키는 폴더에서 읽습니다(위 "지도 버전 고르기"). 다른 폴더는 `map_dir:=<폴더>`로 줍니다. 파일이 없으면 노드를 띄우기 전에 멈추고 없는 파일을 알려 줍니다.
- 시뮬레이터와 Nav2는 같은 ROS 도메인이어야 합니다. 같은 PC에서 다른 시뮬레이터와 겹치지 않게 하려면 T1에 `ROS_DOMAIN=<n>`, T2·T3 셸에 `export ROS_DOMAIN_ID=<n>`을 같이 줍니다.
- `NAV=1`이면 시뮬레이터가 창 없는 모드에서도 실시간(50 Hz)으로 돕니다. Nav2가 실시간으로 명령을 내기 때문입니다.
- 도착하면 섭니다. 속도 명령이 0(판정기의 정지 기준 0.05 m/s·0.05 rad/s 아래)인 채로 0.5 s가 지나면, 시뮬레이터가 정책 출력 대신 0.5 s에 걸쳐 기본 자세로 옮겨 세웁니다. 판정은 `STANDING`이 됩니다. 새 목표로 명령이 오면 그 스텝부터 정책이 다시 걷습니다. 이유는 아래 "알려진 한계"이고, `NAV_STAND=0`이면 끕니다.

## RViz

launch는 기본으로 [`config/sim_nav2.rviz`](config/sim_nav2.rviz)로 RViz를 띄웁니다(rviz2 기본 플러그인만 씀, 끄려면 `rviz:=false`). Nav2가 이미 떠 있으면 RViz만 따로 띄웁니다.

```bash
./docker/hn sim bash -c 'rviz2 -d $(ros2 pkg prefix --share hn_nav2_sim)/config/sim_nav2.rviz --ros-args -p use_sim_time:=true'
```

- **Fixed Frame `pair360_map`, 시점은 `trunk`를 따라감(TopDownOrtho, 1 m = 20 px):** 지도는 x −82.5..78.5, y 63.5..225 m라 지도 좌표 원점 (0, 0)이 지도 밖입니다. 시점을 원점에 두면 지도가 안 보이고, 거기 찍은 목표는 플래너가 `Goal Coordinates ... was outside bounds`로 거절합니다.
- **`use_sim_time:=true`가 꼭 필요합니다:** rviz2는 기본으로 시스템 시간을 씁니다. 그러면 '2D Goal Pose'의 시각이 Nav2(시뮬레이션 시간, 수백 s)보다 훨씬 미래라서, `pair360_map`이 아닌 frame(예: Fixed Frame `trunk`)으로 찍은 목표는 `bt_navigator`가 `Lookup would require extrapolation into the future`로 변환하지 못하고 버립니다(2026-11-30, MuJoCo에서 재현).
- **목표는 '2D Goal Pose'(단축키 `G`)로 지도의 흰 칸(도로)에 찍습니다.** 회색은 지도 밖, 검정은 막힌 칸입니다. Global Costmap 층에서 진한 칸은 금지 구역·이동 금지·장애물입니다. '2D Pose Estimate'는 뺐습니다. 위치추정 노드가 없고 시뮬레이터가 정답 위치를 내기 때문입니다.
- 표시: S-017 지도, global·local costmap, NavFn 경로(`/plan`, 빨강), RPP가 따르는 경로(`/received_global_plan`, 파랑), RPP 충돌 검사 호(`/lookahead_collision_arc`, 노랑), footprint, LiDAR 점군(`/lidar/points` 높이 색, `/lidar/obstacle_points` 빨강), TF(`trunk`, `mlx_lidar`). 금지 구역 마스크와 시뮬레이터 이동 금지 층은 꺼 두었습니다(Displays에서 켤 수 있음).
- RViz에서 'Save Config'를 하면 설치 폴더의 복사본에 저장되고 저장소 파일은 그대로입니다. 저장소 파일을 바꾸려면 직접 고칩니다.

## 시뮬레이터 이동 금지 층

지형 팀이 mesh_v3에 넣은 이동 금지 hfield(연석, 화단 등을 지면 위 0.1~0.8 m 벽으로 막은 것)는 세 시뮬레이터에서 충돌체입니다. 그런데 S-017 Nav2 지도에는 이 층이 들어가지 않습니다(PR #29 README). 2026-11-30 기준 Nav2 도로 칸의 9.5%(30,965칸)가 시뮬레이터에서는 이동 금지입니다.

이 층이 없으면 Nav2가 시뮬레이터에서는 지나갈 수 없는 곳으로 경로를 냅니다. 실제로 S-009 데모 구간에서 경로 A 동쪽 (−7.9, 184.55)의 폭 0.1 m 홈(남쪽 0.8 m 벽과 북쪽 0.15~0.3 m 턱 사이)으로 경로가 나서 로봇이 멈췄습니다. LiDAR가 턱을 장애물로 봤지만, 로봇이 이미 그 칸에 들어가 있어서 경로를 바꾸지 못했습니다.

그래서 `tools/map/sim_nogo_mask.py`가 만든 그림(이동 금지 = 점유, 나머지 = 모름)을 `sim_nogo_server`가 `/sim_nogo_map`으로 내고, global costmap의 두 번째 static layer가 최댓값으로 얹습니다. S-017 지도는 바꾸지 않습니다. 실제 도로와 지형 팀 이동 금지 중 어느 쪽이 맞는지는 S-017, S-009 담당자와 지형 팀이 정할 일입니다.

## 기동 순서와 금지 구역 검사

launch의 노드는 모두 `autostart: false`로 뜨고, `bringup`(이 패키지)이 lifecycle manager를 차례로 켭니다. 앞 단계의 노드가 모두 `active`가 돼야 다음으로 넘어갑니다.

1. `filter_mask_server`, `costmap_filter_info_server`
2. `controller_server`, `planner_server`(local·global costmap), `behavior_server`, `bt_navigator`, `waypoint_follower`
3. `sim_nogo_server`, `map_server`

금지 구역 마스크가 비용지도보다 늦게 도착하면 첫 갱신에서 빠져 일부만 반영되므로(PR #29 README), 이 순서를 강제합니다. 그다음 `/keepout_filter_mask`의 통행 불가 칸이 `/global_costmap/costmap`에서 모두 lethal인지 확인합니다. 마스크는 도로 밖과 지도 밖 전체를 막으므로 100%여야 `PASS`입니다. 실패하면 launch 전체를 내립니다. 검사를 끄려면 `check:=false`를 줍니다.

## frame과 토픽

| 이름 | 타입·frame | 내는 쪽 |
| --- | --- | --- |
| `/tf_static` | `pair360_map` → `odom`(항등), `trunk` → `mlx_lidar`(URDF `front_lidar` 장착 위치) | 시뮬레이터 |
| `/tf` | `odom` → `trunk` | 시뮬레이터 |
| `/odom` | `nav_msgs/Odometry`, `odom` → `trunk` | 시뮬레이터 |
| `/localization/odometry`, `/localization/status` | S-005 대시보드 인터페이스(`pair360_map` → `mlx_lidar`, 항상 `TRACKING`) | 시뮬레이터 |
| `/lidar/points` | `sensor_msgs/PointCloud2`, `mlx_lidar`. 지면과 장애물 | 시뮬레이터 |
| `/lidar/obstacle_points` | 같은 scan에서 지면이 아닌 점만. costmap obstacle layer 입력 | 시뮬레이터 |
| `/map`, `/keepout_filter_mask` | `nav_msgs/OccupancyGrid`, `pair360_map`, 0.1 m | 이 launch |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 controller → 시뮬레이터(정책 명령, ±1.0 m/s·rad/s로 자름, 0.5 s 안 오면 정지) |

- `pair360_map` → `odom`이 항등인 것은 시뮬레이터가 정답 위치를 알기 때문입니다. 실기에서는 위치추정(S-005)이 이 변환을 냅니다.
- LiDAR 점군은 정책 LiDAR와 같은 ML-X 120 설정(G-012: 장착 위치, 시야 120° × 35°, 가로 2°, 15채널, 6 m, 20 Hz)입니다. 정책 입력과 달리 지형, 이동 금지 구역, 나무, 박스에 모두 맞습니다. 해상도는 `NAV_LIDAR="가로deg,채널,거리m"`로 바꿀 수 있지만, MuJoCo는 높이면 실시간보다 느려집니다(가로 1°, 29채널, 15 m에서 scan 한 번 191 ms).
- 지면과 장애물의 구분은 시뮬레이터 정답(지면 메시에 먼저 맞았는지)입니다. 지형이 경사라서 costmap의 높이 기준으로는 지면을 가를 수 없습니다. 실기에서는 지면 분리를 따로 해야 합니다(S-013).
- 점군은 세 시뮬레이터가 모두 냅니다. MuJoCo는 hfield와 도형에 직접 교차 계산, Isaac Lab은 env의 `MultiMeshRayCaster`, Isaac Sim은 PhysX scene query(`raycast_all`)로 장면의 충돌체에 쏩니다. 어느 쪽도 로봇 몸에는 맞지 않습니다.

## 확인한 것

2026-11-30, `hn:sim-2026.11.1` 컨테이너(ROS 2 Jazzy, Nav2, Isaac Lab 3.0.0, MuJoCo 3.12.0), v1 `model_4999`, 맵 v3에서 창 없이(실시간) 돌렸습니다. 지도와 금지 구역은 PR #29 브랜치(`ai/s017-nav2-keepout`, 커밋 `f9f7686`)의 파일입니다.

| 시험 | 시뮬레이터 | 결과 |
| --- | --- | --- |
| 기동 순서·금지 구역 검사 | MuJoCo, Isaac Lab(매번) | 세 단계 모두 `active`, 금지 구역·지도 밖 2,264,296칸 100% 통행 불가 `PASS` |
| S-009 데모 전체(출발 (−48.46, 119.61) → 목표 (21.9, 184.4)), 경로 위 박스 0.6 × 0.6 × 0.8 m | Isaac Lab | `SUCCEEDED`. 132.2 m를 약 284 s(평균 0.47 m/s), "진전 없음" 0번. 박스 중심까지 최소 0.91 m(박스 옆을 y 120.33~120.72로 지남, 박스 y 119.3~119.9). 상태 판정 `FALLEN`·`TILTING` 0 |
| 12 m 목표, 박스 없음 / 있음 | MuJoCo / Isaac Lab | 둘 다 `SUCCEEDED`, 목표 0.3 m 안 |
| `/cmd_vel` 추종(직접 발행) | MuJoCo, Isaac Lab | 명령이 있으면 `WALKING`, 0.5 s 끊기면 섬. `/odom` 50 Hz, 점군 20 Hz |
| 도착 뒤 정지(`run_route_nav2.sh`, 기본 박스, 목표 (−36.46, 119.61) 12 m) | MuJoCo, Isaac Lab | 둘 다 `SUCCEEDED`(목표 0.46·0.47 m 앞). 도착 1.1·0.6 s 뒤 `STANDING`, 도착 5 s 뒤부터 55 s 동안 0.3·0.1 cm 이동. 넣기 전에는 약 2 cm/s로 밀리며 `WALKING`으로 남았음. 시작할 때 선 자세에서 정책으로 넘어가 걷는 것도 정상 |
| Isaac Sim 점군과 박스 회피(같은 조건, 2026-12-01) | Isaac Sim | `SUCCEEDED`(목표 0.50 m 앞). 점군 20 Hz(200 s에 4,000건), 박스 중심까지 최소 0.86 m(박스 옆을 y 120.21~120.53으로 지남, 박스 y 119.3~119.9). 도착 0.9 s 뒤 `STANDING`. 실시간 대비 약 3.6% 느림(시뮬레이션 200 s에 207 s) |

시뮬레이터 이동 금지 층을 넣기 전에는 같은 S-009 구간에서 (−9.8, 184.5)에 멈춰 실패했습니다(위 "시뮬레이터 이동 금지 층").

## 알려진 한계

- **정책은 명령 0에서 서지 못함**: 정책(`model_4999`)은 걷다가 명령이 0이 되면 제자리걸음을 하며 몸통이 약 2 cm/s로 밀립니다(MuJoCo, 2026-11-30). 속도가 0.01~0.14 m/s로 흔들려 판정이 `STANDING`으로 돌아오지 않고 `WALKING`으로 남습니다. 그래서 시뮬레이터 쪽에서 명령 0이 이어지면 기본 자세로 세웁니다(위 "실행"). 이것은 시뮬레이터 하네스의 처리라 실기 보행 러너에는 없습니다. 실기에도 같은 정지 처리를 둘지, 정책이 명령 0에서 서도록 학습할지는 보행 정책 담당과 정할 일입니다.
- **기동 요청 재시도**: Isaac Lab과 같이 돌리면 서비스가 보인 직후의 첫 lifecycle 요청이 사라지는 일이 한 번 있었습니다. `bringup`이 15 s 동안 응답이 없으면 `is_active`로 확인하고 다시 요청합니다.
- **지도 범위**: Isaac 지형 메시는 `NAV=1`이면 지도 전체(`pair360_map_v3/derived_full`, `tools/map/hfield_scene_import.py --margin 1000`)를 씁니다. 경로 A용 메시(30 m 둘레)로는 S-009 출발점이 메시 밖이라 시작하자마자 `FALLEN(off_ground)`가 납니다.
- **목표가 이동 금지 칸에 있을 때:** 플래너는 0.5 m 안의 가장 가까운 통행 가능 지점까지만 경로를 냅니다. 목표를 통행 가능한 칸에 줘야 합니다.
- 실기 연결, SW팀 앱의 목표 전달은 확인하지 않았습니다. RViz는 세 시뮬레이터 창 모드에서 확인했습니다('2D Goal Pose'로 목표를 주고 박스 회피까지).

## 설정

[`config/nav2_params.yaml`](config/nav2_params.yaml)입니다. 플래너는 NavFn(A*), 컨트롤러는 Regulated Pure Pursuit(0.5 m/s), footprint는 v1 기본 자세의 범위(trunk 기준 x −0.44..0.30, y ±0.21 m)입니다. 도착 기준은 0.5 m(플래너 허용 오차와 같음)이고 방향은 보지 않습니다.

정책은 작은 속도 명령에 거의 반응하지 않습니다. 그래서 컨트롤러 설정 둘을 맞췄습니다.

- **회전 가속 제한 12 rad/s²:** 정책은 0.1 rad/s 같은 작은 회전 명령에는 거의 돌지 않습니다. 가속 제한을 2.0으로 두면 회전 명령이 "측정 회전 속도(0) + 가속 × 주기"인 0.1 rad/s에 묶여 제자리에 섰습니다. 12로 올려 첫 주기에 0.6 rad/s를 냅니다.
- **목표 앞 최소 속도 0.3 m/s:** 같은 이유로 목표 앞에서 감속을 0.1 m/s까지 하지 않고 0.3 m/s에서 멈춥니다. 회전 구간 최소 속도도 0.3 m/s입니다.
- **도착 기준 0.5 m:** RPP는 경로 끝 0.3 m 안에서 전진을 멈추고 방향만 맞춥니다. 그런데 정책이 명령 0에서도 약 2 cm/s로 밀리고 끝부분 위치가 흔들려서, 기준을 0.3 m로 두면 목표 0.45 m 앞에서 140 s 동안 제자리 회전만 하고 도착이 선언되지 않았습니다(Isaac Lab).

## 시험

```bash
./docker/hn sim bash -c 'cd /workspace/hypernova && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -p no:cacheprovider -q ros_pkgs/hn_nav2_sim/test'
./docker/hn sim bash -c 'cd /workspace/hypernova && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /opt/hn-venv/bin/python -m pytest -p no:cacheprovider -q tests/route_walk'
```

앞의 것은 설정의 frame·토픽이 시뮬레이터와 맞는지, 모든 노드가 시뮬레이션 시간을 쓰는지, lifecycle 관리 대상이 빠짐없는지, RViz 설정의 frame·토픽이 Nav2 설정과 맞는지 봅니다. 뒤의 것은 시뮬레이터 쪽 코드(박스 지정, 점군, 도착 뒤 정지 처리)를 봅니다.
