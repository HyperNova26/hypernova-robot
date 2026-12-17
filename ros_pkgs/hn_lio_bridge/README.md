# hn_lio_bridge

2026-12-17 기준입니다. Super-LIO(Liansheng-Wang/Super-LIO ROS 2, 커밋 `f89f48d`)가 내는 위치와 점군을 Nav2 계약([`hn_nav2_sim`](../hn_nav2_sim/README.md)과 같은 frame·토픽)으로 바꾸는 노드와 launch입니다. 대상 하드웨어는 사족 로봇(SOSLAB ML-X 120°, 20 Hz, IMU, Jetson Orin Nano, ROS 2 Jazzy)이지만 **실기와 실제 bag으로는 아직 돌려 보지 않았습니다**(아래 "확인하지 않은 것").

## 무엇이 문제였나

기존 Super-LIO 연결(`ros_pkgs/operator/localization_dashboard/replay/run_bag_superlio.sh`)은 대시보드 전용입니다. Super-LIO 소스(`f89f48d`, `src/super_lio/src/ros/ROSWrapper.cpp`, `src/lio/super_lio.cpp`, `src/lio/ESKF.cpp`)를 직접 읽어 확인한 결과, Nav2 계약과 아래가 맞지 않았습니다.

| 문제 | 근거(Super-LIO `f89f48d` 소스, 이 저장소) |
| --- | --- |
| `odom` frame과 `/odom` 토픽이 없음 | Super-LIO는 `/lio/odom`(frame `world`)만 냅니다. Nav2(`nav2_params.yaml`)는 `odom_topic: /odom`, local costmap `global_frame: odom`, `robot_base_frame: trunk`를 씁니다. 실기에서 `odom → trunk`를 내는 곳이 없었습니다(`docs/interfaces/sw-contract.md` "미결정"에도 적혀 있음) |
| Super-LIO 자체 TF `world → imu` | `pub_odom()`이 `TransformBroadcaster`로 항상 `world → imu`를 냅니다. 끄는 파라미터가 없습니다. Nav2 나무(`pair360_map → odom → trunk`)와 따로 노는 두 번째 나무가 생기고, `imu`를 `trunk` 아래에도 두면 부모가 둘이 됩니다 |
| `child_frame_id`가 빈 값 | `pub_odom()`이 child를 채우지 않습니다. pose는 IMU 몸체(`world ← imu`)입니다 |
| twist frame | `/lio/odom` twist.linear는 ESKF 상태 `v`, 곧 IMU 원점 속도를 **world frame**으로 적은 값이고 twist.angular는 0입니다. `nav_msgs/Odometry`의 twist는 child frame 기준이어야 하고, Nav2 controller가 이 값을 씁니다. 각속도는 IMU 주기의 `/lio/imu/odom` twist.angular(바이어스를 뺀 자이로, IMU frame)에만 있습니다 |
| `pair360_map → odom` 출처 없음 | 정합은 11-15 bag 하나의 정적 값(`replay/registration/1115_superlio.env`, `pair360_map ← world`)뿐이고 재위치추정은 없습니다 |
| 지도 점군이 없음 | `lio.output.ml_map`, `plan_env_world`, `plan_env_body`, `planner`는 파라미터만 읽고 코드에서 쓰지 않습니다(`f89f48d` 전체에서 `g_2_ml_map` 등을 읽는 곳 없음). 나오는 점군은 scan마다의 `/lio/cloud_world`(frame `world`, `lio.output.map: true`일 때)뿐입니다. `/lio/global_map`은 재위치추정 노드(`relocation_node`)에만 있습니다 |
| QoS | Super-LIO 발행은 모두 기본값(reliable, volatile): `/lio/odom` depth 100, `/lio/cloud_world`·`/lio/imu/odom` depth 10. 지도처럼 늦게 붙는 구독자(RViz)가 받아야 하는 토픽이 transient_local이 아닙니다. 입력 구독은 best_effort(IMU depth 500, LiDAR depth 20)입니다 |
| 외부 파라미터 읽는 순서 | `lio.extrinsic.lidar_imu`의 회전 9개를 Eigen `M3(const float*)`로 읽어 **열 우선(column-major)** 으로 해석합니다. `super_lio_mlx.yaml` 주석의 "R row-major"와 다릅니다. 지금 값 Rx(π)는 대칭이라 결과가 같지만, 대칭이 아닌 회전을 넣으면 전치가 됩니다 |
| `use_sim_time` | Super-LIO는 메시지 시각으로 stamp를 찍고 처리 루프는 wall timer라 `use_sim_time`과 상관없습니다. 브리지와 그 밖의 노드는 bag 재생이면 `use_sim_time:=true`여야 TF 조회가 맞습니다 |
| `/lidar/points` 이름 충돌 | 대시보드 재생은 `/lio/cloud_world`(world frame 등록 scan)를 `/lidar/points`로 remap합니다. Nav2 시뮬레이터 계약에서 `/lidar/points`는 `mlx_lidar` frame 센서 점군입니다. 이 launch는 remap하지 않습니다 |

## 무엇을 하나

`odom`을 Super-LIO `world`와 같은 frame으로 둡니다(`world`는 시작 때 중력 정렬, 원점은 시작 IMU 위치). 그래서 기존 정합값(`pair360_map ← world`)을 그대로 `pair360_map → odom`에 씁니다.

```text
pair360_map ──(정적, 초기 정합)──> odom ──(/lio/odom마다)──> trunk ──(description/ URDF)──> mlx_lidar
                                    └─(정적 항등 별칭)─> world        └─(정적, 브리지 계산)──> lio_imu
```

| 이름 | 타입·frame | QoS | 내는 쪽 |
| --- | --- | --- | --- |
| `/odom` | `nav_msgs/Odometry`, `odom` → `trunk`. twist는 `trunk` frame(레버암 포함). 공분산 0(Super-LIO가 내지 않음) | reliable, depth 10 | 브리지 |
| `/tf` `odom` → `trunk` | `/lio/odom`과 같은 stamp(scan 끝 시각) | 표준 | 브리지 |
| `/tf_static` `pair360_map` → `odom` | 파라미터 `map_to_odom.*` 또는 `registration_env`(START_X..START_YAW, m·rad) | 표준 | 브리지 |
| `/tf_static` `odom` → `world` | 항등. `/lio/path`, `/lio/cloud_world` 같은 원래 토픽도 RViz에서 보이게 함 | 표준 | 브리지 |
| `/tf_static` `trunk` → `lio_imu` | (trunk → `mlx_lidar` TF) · (`lio.extrinsic.lidar_imu`)⁻¹. Super-LIO IMU 몸체 | 표준 | 브리지 |
| `/tf_static` `trunk` → `front_lidar`, `front_lidar` → `mlx_lidar`(항등) | URDF 고정 관절. `urdf:=`를 줄 때만 | 표준 | `robot_state_publisher`, `static_transform_publisher` |
| `/lio/tf` | Super-LIO의 원래 `world → imu`. Nav2 나무에서 떼어 둔 것 | 표준 | Super-LIO(`-r /tf:=/lio/tf`) |
| `/lio/cloud_registered` | `sensor_msgs/PointCloud2`, frame `odom`. `/lio/cloud_world`와 같은 점(frame 이름만 바꿈) | sensor-data(best_effort, depth 5) | 브리지 |
| `/lio/map` | `sensor_msgs/PointCloud2`, frame `pair360_map`(`map_cloud_frame`). 등록 scan을 0.5 m voxel로 쌓은 것, 최대 100만 점, 2 s마다 | reliable, transient_local, depth 1 | 브리지 |

- 외부 파라미터는 새로 적지 않습니다. LiDAR 장착(`trunk → mlx_lidar`)은 TF(`description/`의 URDF 또는 시뮬레이터)에서, LiDAR-IMU는 Super-LIO 설정 파일(`lio_params`)에서 읽습니다. launch가 같은 파일을 브리지에도 주고, 브리지는 `lio.extrinsic.lidar_imu`만 씁니다. 읽는 방식은 Super-LIO와 같이 열 우선입니다.
- 각속도는 `/lio/imu/odom`의 자이로를 씁니다(`/lio/odom` stamp와 0.1 s 안일 때). 없으면 이웃한 `/lio/odom` 두 자세의 차분, 그것도 없으면 0입니다.
- `child_frame_id`는 비었거나 `imu`(`lio_child_names`)일 때만 IMU 몸체로 받습니다. header frame이 `world`가 아니거나 child가 다른 이름이면 버리고 경고합니다. `trunk → mlx_lidar` TF가 오기 전의 `/lio/odom`도 버립니다.
- bag을 처음부터 다시 재생해 시간이 거꾸로 가면 각속도 차분과 누적 지도를 비웁니다.
- 대시보드의 `/localization/odometry`(`pair360_map → mlx_lidar`)는 지금처럼 `adapters/lio_adapter.py`가 냅니다. 이 나무에서는 `--child-default lio_imu`로 주면 `pair360_map → odom → world`와 `lio_imu → mlx_lidar`를 TF로 찾습니다.

**TODO(S-005): 재위치추정이 없습니다.** `pair360_map → odom`은 시작 때 정한 정적 변환이라 LIO drift를 고치지 않고, 다른 장소나 다른 시작 자세에서는 맞지 않습니다. 재위치추정 노드가 생기면 `publish_map_to_odom:=false`로 끄고 그쪽이 냅니다. 그때 `/lio/map`은 `map_cloud_frame:=odom`으로 바꿉니다.

## 실행

빌드(컨테이너 안, 저장소 루트):

```bash
cd /workspace/hypernova && unset VIRTUAL_ENV && colcon build --base-paths ros_pkgs --packages-select hn_lio_bridge
source install/setup.bash
```

### bag 재생(11-15 손 리그 기록)

`Dockerfile.superlio` 이미지(`hn:ros-2026.10.1-local-superlio`, Super-LIO가 `/opt/superlio_ws`에 있음) 안에서 돌립니다. 손 리그에는 `trunk`가 없으므로, 시험용으로 URDF의 LiDAR 장착 위치에 리그가 달렸다고 보고 `urdf:=`로 `trunk → front_lidar → mlx_lidar`를 냅니다.

```bash
source /opt/superlio_ws/install/setup.bash
R=/workspace/hypernova/ros_pkgs/operator/localization_dashboard/replay
ros2 launch hn_lio_bridge super_lio_nav2.launch.py use_sim_time:=true \
  lio_params:=$R/super_lio_mlx.yaml registration_env:=$R/registration/1115_superlio.env \
  urdf:=/workspace/hypernova/description/hn_v1_hyper/hypernova_hyper.urdf
# 다른 셸
ros2 bag play <BAG_DIR> --clock --read-ahead-queue-size 2000
```

이 경우 `pair360_map → trunk`의 위치는 손 리그 IMU 위치에서 URDF 장착 오프셋만큼 옮긴 가상의 몸통입니다. 정합값(`1115_superlio.env`)이 같은 Super-LIO `world` 기준이라 `pair360_map → mlx_lidar`는 대시보드 재생과 같아야 합니다.

### 실기

```bash
ros2 launch hn_lio_bridge super_lio_nav2.launch.py lio_params:=<로봇용 Super-LIO yaml> \
  urdf:=<저장소>/description/hn_v1_hyper/hypernova_hyper.urdf [registration_env:=<정합 env>]
```

- 로봇용 Super-LIO 설정 파일은 아직 없습니다. `super_lio_mlx.yaml`은 손 리그(MPU-9250, IMU z 아래) 기준입니다. 로봇 IMU의 토픽(`lio.ros.imu_topic`, SW 계약은 `/sw/device/imu`), LiDAR 토픽, LiDAR-IMU 외부 파라미터(`lio.extrinsic.lidar_imu`)를 로봇에 맞춰 새로 적어야 합니다.
- `registration_env`가 없으면 `pair360_map → odom`은 항등입니다. 실기 시작 자세가 `pair360_map`의 어디인지 정하는 방법(초기 자세 입력 또는 재위치추정)은 아직 없습니다.
- Nav2 설정은 아직 시뮬레이터용(`hn_nav2_sim`, 모든 노드 `use_sim_time: true`, 장애물 입력 `/lidar/obstacle_points`)뿐입니다. 실기에서 쓰려면 `use_sim_time: false`인 실기용 설정과 실기 `/lidar/obstacle_points` 발행 노드가 필요합니다.
- Super-LIO를 따로 띄울 때(`start_lio:=false`)도 반드시 `--ros-args -r /tf:=/lio/tf`를 줍니다.

### 주요 launch 인자

| 인자 | 기본값 | 뜻 |
| --- | --- | --- |
| `lio_params` | (필수) | Super-LIO 설정 파일. 브리지도 `lio.extrinsic.lidar_imu`를 여기서 읽음 |
| `registration_env` | 빈 값 | `pair360_map ← odom` 초기 정합(START_X..START_YAW). 빈 값이면 `config/lio_bridge.yaml`의 `map_to_odom.*`(항등) |
| `use_sim_time` | `false` | bag 재생이면 `true` |
| `start_lio` | `true` | `false`면 브리지만 |
| `urdf` | 빈 값 | 주면 `robot_state_publisher`로 URDF 고정 관절 TF를 냄 |
| `urdf_lidar_frame` / `lidar_frame` | `front_lidar` / `mlx_lidar` | 둘이 다르면 항등 별칭 TF를 붙임(시뮬레이터도 `front_lidar` 장착 위치를 `mlx_lidar`로 냄) |
| `bridge_params` | `config/lio_bridge.yaml` | 브리지 파라미터 |

## 시험

```bash
# ROS 2 Jazzy 환경(컨테이너 또는 RoboStack), 저장소 루트
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -p no:cacheprovider -q ros_pkgs/hn_lio_bridge/test
```

- `test_lio_math.py`(ROS 없이 numpy): frame 합성(`odom → trunk → imu` = Super-LIO `world → imu`), twist 변환(강체 운동의 수치 차분과 비교, 레버암·장착 회전), 각속도 차분, 빈 child 처리, `lidar_imu` 열 우선 해석, 저장소의 `super_lio_mlx.yaml`·`1115_superlio.env`·`1115_superlio.json` 읽기, 누적 지도.
- `test_bridge_ros.py`(rclpy가 있을 때): 실제 DDS 위에서 Super-LIO처럼 생긴 합성 발행자(`/lio/odom` frame `world`·빈 child·world frame 속도·각속도 0, `/lio/imu/odom`, `/lio/cloud_world`)와 `trunk → mlx_lidar` 정적 TF를 주고 `/odom`의 frame·stamp·pose·twist, TF `pair360_map → trunk`와 `pair360_map → mlx_lidar`, `/lio/cloud_registered`·`/lio/map`(transient_local)의 frame과 점을 확인합니다. 별도 `ROS_DOMAIN_ID`(기본 87)를 씁니다.

2026-12-17 결과(RoboStack ROS 2 Jazzy, Python 3.12, numpy 2.5, 리눅스 x86_64 컨테이너, Docker 없음): 17개 모두 통과.

## 확인한 것

- Super-LIO `f89f48d` 소스를 직접 읽어 위 표의 토픽·frame·QoS·TF를 확인했습니다. Super-LIO를 빌드하거나 실행하지는 않았습니다.
- 브리지 단위·통합 시험(위 "시험").
- launch(2026-12-17, 같은 환경, `colcon build`를 저장소 밖 작업 폴더에): `start_lio:=false`, `lio_params:=…/replay/super_lio_mlx.yaml`, `registration_env:=…/registration/1115_superlio.env`, `urdf:=description/hn_v1_hyper/hypernova_hyper.urdf`로 띄우고, Super-LIO 대신 같은 형식의 합성 발행자(20 Hz `/lio/odom`·`/lio/imu/odom`, `/lio/cloud_world` 500점)를 붙였습니다. `tf2_echo pair360_map mlx_lidar`가 `pair360_map → odom → trunk → front_lidar → mlx_lidar` 사슬로 풀리고, `pair360_map → odom`이 `1115_superlio.env` 값(−48.414, 119.613, 1.463 m, rpy 0.023, −0.061, 1.776 rad)과 같았습니다. `/odom`은 `odom → trunk`, 20.0 Hz였고, `/lio/map`은 reliable + transient_local로 frame `pair360_map`, 499점이 나중에 붙은 구독자에게도 왔습니다. `/lio/cloud_registered`는 frame `odom`입니다.
- 같은 나무에서 대시보드 어댑터(`adapters/lio_adapter.py --child-default lio_imu`)가 `/localization/odometry`를 냈습니다(TF가 갖춰지기 전 첫 1건만 버림).
- TF remap: Super-LIO와 같은 C++ `tf2_ros` 발행자(`static_transform_publisher`)에 `--ros-args -r /tf_static:=/lio/tf_static`을 주면 발행자가 `/lio/tf_static`에만 생기는 것을 봤습니다. `/tf` remap은 같은 규칙이지만 Super-LIO 자체로는 확인하지 않았습니다.

## 확인하지 않은 것

- 실기(사족 로봇, ML-X, Orin Nano)와 실제 bag(11-15 기록)으로 브리지를 돌리지 않았습니다. Docker 데몬이 없는 환경에서 만들었습니다.
- Super-LIO 실행 결과의 TF remap(`-r /tf:=/lio/tf`)과 `/lio/imu/odom` 각속도 값.
- 외부 파라미터가 보정되지 않았습니다. LiDAR 장착(URDF `front_lidar`, 위치·15° 숙임 모두 가정값)과 LiDAR-IMU(손 리그 Rx(π), 평행이동 모름) 모두 그렇습니다. 실기 IMU 장착은 아예 값이 없습니다.
- Nav2와 실제로 이어 주행하지 않았습니다. `/odom` twist가 Nav2 controller(RPP)에 맞는지, 20 Hz `odom → trunk`가 costmap·controller에 충분한지(시뮬레이터는 50 Hz) 보지 않았습니다.
- Jetson Orin Nano에서 누적 지도(Python, voxel 0.5 m)의 CPU 부하.
- 재위치추정(TODO S-005), 공분산.
