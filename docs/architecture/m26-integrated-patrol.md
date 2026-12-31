<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M26 · 캠퍼스 3D 통합 순찰과 재기동

2026-12-31 · HYPER v1 한 대 · [인수 조건](./firmware-system-acceptance.md) · [로컬 관제](../../ros_pkgs/hn_gateway/README.md)

**전정대 1 m 직선 왕복, 횡단자 감지와 스캔 만료 시 지지 정지를 확인했다. 모터 응답 CRC 오류에서는 지지에 실패했다.**
12축 제동 응답을 전부 받은 뒤에도 몸통이 지면에 닿았다. 실물 구동과 정책 배포는 미승인이다.

## 1. 관제에서 모의 관절까지

1. 웹에서 전정대 임시 충전소 (−48.46, 119.61) m → W1 (−47.46, 119.61) m → HOME을 등록한다.
   [M26 관제](../../ros_pkgs/hn_gateway/hn_gateway/sensor_gateway.py)는 한 번 기동할 때 승인된 이 임무만 한 번 허용한다.
   경로 편집, 수동 조종, 강제 귀환과 중단 후 재출발은 잠근다. 일반 대기열과 수동 인계 시험은 [M24](./m24-web-patrol.md)에 남겨 둔다.
2. ROS 2 Jazzy와 Fast DDS 동기 발행으로 Nav2의 경로 추종 결과를 받는다. M26에서만 제자리 회전을 끄고 후진을 켠다.
   같은 직선 구간에 재진입할 때 투영점이 구간 안에 있고 편차가 20 cm 이내이며 목표까지 기체 폭을 포함한 통로가 비었을 때만 짧은 수직 연결선을 생략한다.
3. [통합 시험 기체](../../ros_pkgs/hn_patrol/test/integrated_plant.py)는 세션·목표·이동 허가와 M1 관측 시각을 다시 확인한다.
   남은 허가가 23 ms 미만이면 이동을 막는다. 최대 40 ms를 모의 시계로 옮기고 MCU 마감은 2 ms 앞당긴다.
4. [보행 시험 코드](../../firmware/hn_control/test/m26_loop.py)는 50 Hz로 M21 세션에 명령과 직전 주기의 확인된 12축 속도 응답을 전달한다.
   첫 주기는 정지 명령으로 시작한다. 호스트에서 컴파일한 C 펌웨어와 C++ 브리지가 R7 구성으로 IF-12 묶음과 4개 모의 버스의 GO 모터 바이트를 처리한다.
   명령을 해석한 모터 모델의 토크가 MuJoCo 기체를 움직인다. 물리 관측은 800 Hz이며 개별 전송 시각에도 물리를 진행한다.
5. 몸체 변위와 회전에 오차를 넣고 [M25](./m25-sensor-patrol.md)의 3 m 수평 거리 관측을 10 Hz, 180방향으로 생성한다.
   위치 추정값을 TF, 주행거리계, 지도 검사, 관제와 다음 Nav2 제어에 쓴다. 후진을 위해 통로 감시를 앞뒤로 적용한다.
   W1에서는 네 발 지지와 정지를 확인하고 모의 경고등의 16×16 영상, 이상 판정과 확인자를 기록한다. 새 허가 세대로 후진 복귀한다.

기체는 HYPER v1 충돌 모델과 캠퍼스 v3의 3D 지형을 사용한다. 거리 관측은 2D 격자 기반이며 모의 횡단자는 센서와 간격 계산에만 등장한다.
실제 LiDAR 드라이버, 카메라 인식, 물체 충돌 반응과 도킹·충전은 이번 시험 범위 밖이다.

### 보행과 정지의 해석

`StraightTrot`는 Nav2 종방향 명령 부호로 전진·후진을 선택하는 3 Hz 시험 보행이다. 0.4초 동안 진폭을 높이고 감속 구역에서는 보폭 진폭을 70%로 낮춘다.
명령 속도 크기와 각속도를 추종하지 않으므로 실제 모의 속도는 요청보다 클 수 있다. 곡선·회전과 감속 거리 성능은 미검증이다.
기존 4999 모델은 공통 준비 단계에서 내보내 파일 무결성만 확인한다. 보행에 학습 정책을 사용하거나 다시 학습하지 않았다.

W1에서는 10주기에 걸쳐 기준 자세로 돌아간다. 반대 방향으로 출발하려면 새 허가와 401개 연속 표본(0.5초)이 필요하다.
네 발 접지, 수평·수직 속도 각각 0.02 m/s 미만, 각 축 몸체 각속도 0.05 rad/s 미만, 최대 관절 속도 0.02 rad/s 이하를 검사한다.
자체 충돌, 몸통 접촉, M18 명령 범위 이탈과 관측 누락을 감시한다. 종료·고장 시 보행 출력을 닫고 [M23.1](./m23-1-safe-stop.md)의 정지 판정을 별도로 수행한다.
사후 판정에서 복구 자격을 시험하는 복사본은 웹 세션을 재승인할 수 없다.

## 2. 통합 시험 결과

각 실행은 새 로컬 도메인에서 시작했다. 정지 요청 주기부터 5초를 추가 관찰했다.
지지 확인 시간은 정지 요청부터 C 관측기가 연속 안정 조건을 확인할 때까지다. 최대 이탈은 같은 구간에서 정지 요청 위치를 기준으로 측정했다.

| 조건 | 50 Hz 주기 | 임무 판정 | 지지 확인 | 최대 이탈 |
| --- | ---: | --- | ---: | ---: |
| `patrol` | 963 | W1 이상 확인 후 HOME 도착 | 2.495초 | 3.79 cm |
| `crossing` | 576 | `HELD / OBSTACLE_BLOCKED` | 3.219초 | 5.08 cm |
| `scan` | 568 | `HELD / SCAN_STALE` | 3.123초 | 6.92 cm |
| `crc` | 563 | `HELD / MOTOR_CRC` | **UNSAFE** | 3.63 cm |

- 정상 왕복의 실제 모의 기체 복귀 오차는 6.21 cm였다. 위치 추정 RMS 오차는 0.81 cm, 최대 오차는 3.05 cm였다.
  시험 기준은 각각 20 cm, 10 cm, 15 cm 이하다.
- 횡단 시 20주기 동안 보폭을 줄였다. 기체와 횡단자의 반경을 뺀 최소 간격은 31.59 cm로 시험 하한 10 cm를 넘었다.
  두 센서 고장은 감지 주기 또는 바로 다음 주기에 정지로 전환했다. 세 고장 모두 재출발을 거부했다.
- CRC가 손상된 모터 응답 1건으로 추가 구동을 차단했다. 12축 제동 응답 후에도 관절이 명령 범위를 벗어나고 자체 충돌이 발생했다.
  정지 요청 기준 0.86875초 뒤 몸통이 지면에 닿았다. C 관측기는 166번째 표본에서 위험을 확정했다. 이후도 물리 기록은 5초 끝까지 보존했다.
  **명령 차단과 기체 지지는 별도 인수 조건이다.** 기계적 지지와 전원·제동 대책을 검증하기 전에는 실물 안전을 승인할 수 없다.

[재생 검사](../../ros_pkgs/hn_gateway/test/m26_audit.py)는 네 실행의 2,670주기와 관제 위치 기록 180개를 대조했다.
기록된 입력으로 ASan·UBSan을 켠 별도 빌드를 실행해 버스 응답과 물리 배열을 원본과 일치 비교하고, 센서와 정지 판정을 다시 계산했다.
`PASS M26 record/replay crc HELD UNSAFE`는 지지 실패가 재현됐다는 뜻이다.
관제·순찰 pytest 1,400개와 펌웨어 연동 pytest 73개를 통과했다. Firefox에서 초기 지지, 조종권, 등록, 12축 보행 응답, 점검, 조종권 해제 후 정지를 확인했다.
기존 M25 평면 순찰도 재실행해 성공했다.

## 3. 부하와 재기동

[부하 시험](../../ros_pkgs/hn_gateway/test/m26_load.py)은 왕복 1회와 조종권 해제 후 180초간 초당 10회 상태 조회를 포함한다.
조회 중에는 임무가 없고 명령이 0이며 12축 응답과 지지가 유지돼야 한다. 벽시계로 측정한 호스트 결과다.

| 항목 | 조건 | 측정값 |
| --- | --- | --- |
| 제어 주기 | 평균 45 Hz 이상, 최대 간격 100 ms 미만 | 193.58초, 9,567주기, 49.42 Hz, 최대 27.69 ms |
| 주기 변동 | 99백분위와 25 ms 초과 횟수 기록 | 20.80 ms, 14회 |
| 모터 응답 | 각 관제 주기의 12축 응답 유효, 순번 누락 0건 | 누락 0건 |
| HTTP 조회 | 응답 150 ms 미만 | 1,800회, 최대 41.61 ms |
| 상주 메모리 | 30초 이후 최대 증가 32 MiB 미만 | 기준 862.79 MiB, 최대 증가 0.004 MiB |

상주 메모리는 MuJoCo와 관제를 포함한 Python 프로세스만 측정했다. Nav2와 펌웨어 자식 프로세스는 제외했다.
서버 종료 후 별도 정지 확인 주기는 관제 주기 집계에서 제외한다. 연속 보행 내구성, Jetson 성능과 실시간 마감 보장에는 추가 시험이 필요하다.

- [임무 프로세스](../../ros_pkgs/hn_patrol/test/test_integrated_restart.py)는 가상 24시간에 96건씩 모의 도착과 점검을 처리했다.
  대기 중과 실행 중 각각 SQLite 트랜잭션 도중 자식 프로세스를 종료했다. 가상 48시간 뒤 두 번 재기동해 미완료 쓰기 취소, 무결성, 지난 반복 예약 2건의 중복 없는 취소,
  이전 도착 통지와 승인 거부, 새 승인 전 자동 출발 차단을 확인했다. 24시간 ROS 연속 운전은 미검증이다.
- [모의 MCU](../../firmware/hn_control/test/test_m26_reboot.cpp)는 PCBA와 R7에서 부팅 ID를 변경하고 만료 전의 완전한 이전 명령 묶음을 다시 보냈다.
  수락과 전송은 모두 0건이었다. 별도 모의 정지 증거 4,001개, 새 세대와 현장 확인을 입력한 뒤 새 명령으로만 12축이 응답했다.
  실제 보드의 부팅 ID 생성·보존, 전원 복구와 버스 타이밍은 미검증이다.

## 4. 재현

[ROS 2 Jazzy, Nav2와 지도 준비](../../ros_pkgs/hn_gateway/README.md#m9-캠퍼스-v3와-nav2-연결)를 따른다.
시험 환경은 Linux, MuJoCo 3.12.0, NumPy 1.26.4, C/C++ 컴파일러, CMake와 정책 내보내기용 PyTorch를 사용했다.
Nav2가 별도 경로에 있으면 `HN_NAV2_PREFIX`를 지정한다. 기본 데이터 루트는 `~/hypernova-data`이며 `HN_DATA_DIR`로 변경할 수 있다.

- `nav2_v3/map.yaml`과 `nav2_v3/keepout_mask.yaml` 및 연결된 이미지
- `pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml`과 연결된 이미지
- `pair360_map_v3/src/PAIR360-Go2-mesh_v3/scene/scene.xml`과 지형 파일

저장소 루트에서 목적에 맞는 명령을 실행한다. 기본 실행은 연속된 빈 로컬 도메인 4개를 사용한다.
개별 실행은 `patrol`, `crossing`, `scan`, `crc` 중 하나를 지정한다. 부하 시험과 대화형 서버는 별도 실행한다.

~~~bash
ROS_DOMAIN_ID=65 bash ros_pkgs/hn_patrol/test/verify_sim.sh --m26
ROS_DOMAIN_ID=69 bash ros_pkgs/hn_patrol/test/verify_sim.sh --m26 soak
ROS_DOMAIN_ID=84 bash ros_pkgs/hn_patrol/test/verify_sim.sh --m26 --serve --port 8826
~~~

[관제 화면](http://127.0.0.1:8826/)에서 직접 시험하거나, 새 서버가 준비되면 별도 터미널 두 개에서 다음 명령을 실행한다.

~~~bash
geckodriver --host 127.0.0.1 --port 19246
python3 -B ros_pkgs/hn_gateway/test/m26_browser.py --output /tmp/m26-browser
~~~

기본 실행은 출력된 작업 경로에 시나리오별로 `ticks.jsonl`, `bus.jsonl.gz`, `physics.npz`, `source.json`, `m26.json`, `audit.json`을 남긴다.
`work`에 그 경로를 지정하면 ROS 그래프를 다시 띄우지 않고 다음과 같이 재생할 수 있다.

~~~bash
root=$PWD
build=$(sed -n 's/^M22 build and reports: //p' "$work/m22.log")
source /opt/ros/jazzy/setup.bash
source "$work/install/local_setup.bash"
export PYTHONPATH="$root/ros_pkgs/hn_patrol:$root/ros_pkgs/hn_gateway:$root/policies:$root/tools:$root/firmware/hn_control/test:$root/ros_pkgs/hn_patrol/test:$root/ros_pkgs/hn_device/test:$work/policies/route_walk:${PYTHONPATH:-}"
ASAN_OPTIONS=detect_leaks=0 python3 -B ros_pkgs/hn_gateway/test/m26_audit.py "$work/patrol" \
  --root "$work" --data "${HN_DATA_DIR:-$HOME/hypernova-data}" --bridge "$build/sanitized/loop_bridge"
~~~

정찬원 인터페이스와 기체 입력의 기준은 `44c6847`, 지도와 기본 금지층은 `77df714`다.
캠퍼스 v3 지도와 지형의 출처는 PAIR360 (Kim et al., IEEE RA-L 2024, ODbL 1.0)과 팀 촬영본(2026-11-15)이다.
