<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# 시뮬레이션 실행과 기록 재검증

2027-01-02 · HYPER v1 한 대 · 로컬 MOCK·SIM · [시스템 구성](./single-robot-patrol.md)

**현재 판정은 실물 구동 보류다.** 자동 시험은 정상 동작과 의도한 차단을 재현한다.
[F15](./firmware-system-acceptance.md#제어권과-고장-처리)는 일부 고장에서 기체 지지에 실패한다. [F16](./patrol-execution.md#6-위치-유실과-재승인)은 독립 기준점과 스캔이 일치하는 모의 구간에서만 위치를 복구한다.
12축 순찰은 모의 정책 `CampusTrot`을 사용한다. 학습 정책 4999는 관절 한계 때문에 구동 미승인 상태다.

처음 읽을 때는 [한 대의 실행 흐름](./single-robot-patrol.md)과 [현재 시나리오별 결과](./patrol-scenarios.md)를 먼저 확인한다.
기본 검사는 1절, 캠퍼스 12축 단거리 재현은 2절과 3절을 사용한다.

## 실행과 검증 구분

[기능별 코드 위치](./single-robot-patrol.md#코드-위치)에서 담당 영역과 시험 폴더를 찾을 수 있다. 기존 실행 옵션과 결과 파일명은 그대로 사용한다.

- **순찰 화면**만 열 때는 [순찰 실행기](../../ros_pkgs/hn_patrol/sim/run.sh)를 사용한다. 2절의 지도와 실행 환경을 준비한 뒤 아래 명령을 실행한다.
  출력된 로컬 주소를 열고, 종료할 때 터미널에서 Ctrl+C를 누른다.
- **변경 사항 검증**은 1절의 공통 실행기 또는 각 패키지의 `test/verify_sim.sh`를 사용한다.
  기존 검증 명령에 `--serve`를 붙이면 같은 순찰 실행기로 연결된다.
- 관제·순찰·모터 모의 동작은 각 패키지의 `sim/`에 있다. 검증 코드는 각 패키지의 `test/`, [도구 검사](../../tools/test/), [서버 검사](../../runtime/cloud/test/)에 있다.
  과거 실험 기록을 비교하는 개인용 검사는 공유본의 실행이나 인수 평가에 필요하지 않다.

~~~bash
ROS_DOMAIN_ID=61 bash ros_pkgs/hn_patrol/sim/run.sh --board L3_SIM --m36 --serve
~~~

## 1. 첫 실행

저장소 루트에서 실행한다. [공통 실행기](../../tools/verify_sim.py)는 기존 시험을 순서대로 호출한다.
기본 검사는 지도, ROS, GPU, 보드, 이전 실행 기록이 필요 없다. Ubuntu 24.04의 Python 3.12, GCC, Node.js 22 환경에서 확인했다.

~~~bash
sudo apt-get install build-essential python3-pytest python3-numpy python3-scipy python3-pil python3-yaml nodejs
python3 -B tools/verify_sim.py --check
python3 -B tools/verify_sim.py
~~~

- 기본 검사는 합성 지도에서 임무 큐·충전·재개, 위치 승인, 정책과 호스트 경계, 보드별 핀, 전원 차단, 축별 응답과 관제 화면을 확인합니다.
  v3 지도 원본을 읽는 충전 시험은 전체 실행에서 수행한다.
- [저장소 CI](../../.github/workflows/sim.yml)는 관련 코드의 PR과 수동 실행에 같은 기본 검사를 사용한다. 원격 지도와 실기 접근 권한이 필요 없다.
- 실행기는 새 작업 경로를 출력한다. 로그는 단계별로 분리한다. `--out`을 지정할 때는 **존재하지 않는 경로**를 사용한다.

## 2. 통합 시험 준비

### 기준 코드

| 받은 방식 | 실행 범위 |
| --- | --- |
| 소스 ZIP 또는 얕은 복제본 | 기본 검사, 관제 화면, 전정대 12축 순찰과 가상 충전, 펌웨어 호스트 시험을 실행할 수 있습니다. 압축을 푼 저장소 루트에서 실행합니다. |
| Git 이력을 포함한 복제본 | 위 항목과 함께 `--full`로 소스와 실행 기록을 대조합니다. `--full --l3`는 별도 회로 자료와 교차 빌드 도구도 필요합니다. |

[공통 입력 준비 도구](../../tools/sim_inputs.py)는 ROS 인터페이스, 모터 코덱, Nav2 설정, URDF와 정책 입력을 기준 커밋 `44c6847`에서 가져옵니다.
이력이 없으면 압축에 포함된 기준 파일의 경로와 SHA-256을 대조합니다. 누락되거나 변경된 입력은 빌드 전에 거부합니다.
캠퍼스 지도와 지형은 아래의 별도 자료 9개를 사용합니다. ZIP에 기기 설정이나 과거 빌드 결과를 추가할 필요는 없습니다.

전체 인수 시험을 하려면 Git 복제본에서 아래 명령으로 기준 커밋을 확인합니다. 현재 브랜치에 `main`을 병합할 필요는 없습니다.

~~~bash
git cat-file -e '44c6847207db06d232d8eee19bccab473123f815^{commit}' || git fetch origin main
~~~

L3 회로를 읽는 관측기 시험에는 [추가 기준 파일과 교차 도구](./l3-receiver.md#로컬-재현)가 필요하다.
`--board L3_SIM`은 순찰 모의 기체의 선택이고, `--full --l3`는 수신·가상 제어 시험을 추가하는 옵션이다.

### 실행 환경

| 구분 | 준비 항목 |
| --- | --- |
| ROS | Ubuntu 24.04, `/opt/ros/jazzy`, colcon, ament, ROS 2 메시지 생성기·gtest, `rmw_fastrtps_cpp`, [Nav2](../../ros_pkgs/hn_patrol/README.md) |
| 펌웨어 | CMake, GCC·G++, binutils, `arm-none-eabi-gcc` 및 ARM binutils와 Newlib, [Unicorn 2.1.4](./l3-receiver.md#pcbar7-수신-회귀) |
| 물리·정책 | Python 3.12, NumPy 1.26.4, MuJoCo 3.12.0, PyTorch로 [정책 내보내기](../../ros_pkgs/hn_device_protocol/README.md). 재학습은 실행하지 않는다. |
| 로컬 관제 | OpenSSL, VP8 인코더가 있는 FFmpeg, ffprobe, Python 3.11 이상, [WSS 의존성](../../runtime/cloud/requirements.txt)과 NumPy·SciPy·Pillow·PyYAML. 시험 서버는 127.0.0.1에만 연다. |
| 네트워크 | 비어 있는 로컬 ROS 도메인 8개를 연속 확보한다. 시작값은 1~92, 기본 61이다. [Fast DDS 설정](../../tools/fastdds_sim.sh)은 localhost와 동기 발행을 사용한다. |

ROS가 다른 작업 공간을 상속하지 않는 새 셸을 권장한다. 별도 Nav2 설치의 경우 `HN_NAV2_PREFIX`에 설치 접두 경로를,
PyTorch를 분리한 경우 `HN_ACTOR_PYTHON`에 내보내기용 Python 실행 파일을 지정한다.
WSS 시험은 `HN_CLOUD_PYTHON`, `HN_ACTOR_PYTHON`, `python3` 순으로 처음 지정된 인터프리터를 사용한다.
호스트 계층 시험이 격리된 Python을 사용하므로 기본 과학 계산 패키지는 해당 인터프리터에서 직접 불러올 수 있어야 한다.

### 캠퍼스 자료

`HN_DATA_DIR`의 기본값은 `~/hypernova-data`다. 완성된 파일을 사용한다. 지도 생성이나 점군 변환은 수행하지 않는다.

| 상대 경로 | 필요한 파일 |
| --- | --- |
| `nav2_v3/` | `map.yaml`, `map.png`, `keepout_mask.yaml`, `keepout_mask.png` |
| `pair360_map_v3/derived/nav2_sim_nogo/` | `sim_nogo.yaml`, `sim_nogo.pgm` |
| `pair360_map_v3/src/PAIR360-Go2-mesh_v3/scene/` | `scene.xml`, `hfields/pair360_ground_000.bin`, `hfields/pair360_nogo_000.bin` |

좌표계는 `pair360_map`, 단위는 m, 격자는 0.1 m다. 지도와 통행 금지 마스크, 지형 제한층을 함께 사용한다.
자료 기준은 `77df714`이며 출처는 PAIR360 (Kim et al., IEEE RA-L 2024, ODbL 1.0)과 팀 촬영본(2026-11-15)이다.
[지도 적재](../../ros_pkgs/hn_patrol/README.md)와 [3D 입력 대조](../../ros_pkgs/hn_patrol/sim/gait_assets.py)를 참고한다.

## 3. 통합 실행과 판정

### 전정대 단거리부터 재현하기

~~~bash
ROS_DOMAIN_ID=61 bash ros_pkgs/hn_patrol/test/verify_sim.sh --board L3_SIM --m36 patrol
~~~

제어권이 바뀌면 새 제어권이 설정된 뒤의 관절 응답을 확보할 때까지 정지 자세를 유지합니다.
이때 받은 속도 명령은 저장하지 않습니다. 다음 제어 주기에 관측과 이동 권한을 다시 확인합니다.

출력된 작업 경로의 `patrol/`에서 `audit.json`의 기체·정지 판정, `m36.json`의 두 임무 방문·충전 내역과
`restart.json`의 재기동 결과를 확인한다. [관절 기록 조회](./simulation-guide.md#임무별-12축-기록과-재생)에는
`patrol.db`와 같은 실행의 `patrol.db.joints.sqlite3`가 모두 필요하다. 12축 목표와 응답을 다시 계산하려면 원시 버스와 주기 기록도 보존한다.

[조기 귀환과 장거리 시험](./patrol-scenarios.md#시나리오별-판정)은 별도 실행이다. 단거리 완주로 도서관 왕복을 통과 처리하지 않는다.

### 전체 검사 실행하기

~~~bash
python3 -B tools/verify_sim.py --full --check
run=$(mktemp -d)/hyper
ROS_DOMAIN_ID=61 python3 -B tools/verify_sim.py --full --out "$run"
cat "$run/summary.json"
~~~

`--check`는 도구와 주요 입력의 존재를 확인한다. 실제 빌드, 지도 내용, 통신과 기동 가능 여부는 통합 실행에서 확인한다.
시험은 한 단계가 실패하면 종료하고 해당 로그와 앞 단계 결과를 보존한다.
[M47](./simulation-guide.md#어떤-결과를-신뢰할-수-있는가)부터 통합 검사에 로컬 관제 권한 시험용 OpenSSL과 원시 재생이 포함된다.
추가로 [L3 교차 빌드 환경](./l3-receiver.md)이 있으면 `--full --l3`로 이번 위치 복구 기록을 ARM64에서도 확인할 수 있다.

| 순서 | 결과 위치 | 확인 방법 |
| --- | --- | --- |
| 1 | `quick.log`, `web.log` | 기본 검사와 웹 이벤트 처리 결과를 확인한다. |
| 2 | `ops.json`, `localization.json` | 로컬 관제 역할과 세션 회수, 3 m 스캔의 위치 후보와 이동 차단을 대조한다. |
| 3 | `wss.log`, `crash.json`, `charge.json`, `campus.json` | [M48](./patrol-scenarios.md)의 중계기·가상 로봇 재접속, 순찰 강제 종료와 수동 충전 후 재개를 확인한다. |
| 4 | `firmware.log`, `hn-m38.*/stops/summary.json` | Cortex-M4 CPU와 호스트를 대조한다. 일반 빌드와 ASan·UBSan 재생 결과를 비교하고 지지 실패와 재출발 금지를 분리해 기록한다. |
| 5 | `device.json`, `device-sanitized.json` | 호스트 또는 가상 MCU를 중단한 뒤 이전 허가 수락과 무승인 송신이 0건이고 두 빌드의 결과가 같아야 한다. |
| 6 | `patrol.log`, `hn-m36.*/{recover,mismatch,patrol}/` | 로컬 WSS로 위치 복구 성공, 기준점 불일치 보류, 두 임무와 선충전을 각각 실행한다. 각 폴더의 `audit.json`과 `restart.json`에서 같은 실행 ID와 DB 해시를 확인한다. |
| 6a | `hn-m36.*/link-{auto,position,manual}/`, `monitor.json` | 기체는 유지하고 중계기를 종료하거나 조종권을 회수한다. 단절 후 이동 0건과 정지·재접속 기록을 확인한다. |
| 7 | `observer/summary.json`, 선택 시 `l3/summary.json` | 이번 복구 실행의 `bus.jsonl.gz`를 재생한다. PCBA와 R7의 네 다리 및 선택한 L3의 수신 진단을 확인한다. |
| 8 | `summary.json`, `evidence.json` | [결과 대조기](../../tools/sim_evidence.py)가 같은 입력과 실행 파일에 대해 원시 시계열 재생과 DB 재기동을 반복한다. 검사한 파일 목록과 기능별 판정 근거를 기록한다. |

- `checks_passed=true`는 선택한 시험의 기대 동작이 재현됐다는 뜻이다. 진행 중이나 실패 시에는 `false`이며 `current`에서 해당 단계를 찾는다.
- `safety.f15=FAIL`과 `f16=PARTIAL`인 동안 전체 인수는 `HELD`다. `hardware_approved`와 `policy_approved`는 항상 거짓이다.
  구동 중 회신 수와 수신 시험의 송신 수는 서로 다른 지표다.
- 통합 순찰 재기동 검사는 닫힌 DB의 사본을 두 번 연다. 별도 MOCK 시험에서는 쓰기 도중 프로세스를 강제 종료한다. 임무와 방문 이력은 유지하고 이전 위치 승인·경로 승인·이동 권한은 복원하지 않는다.
  같은 요청 ID의 과거 성공 응답을 다시 읽어도 자동 재출발하지 않는다.
- [별도 누적 인수 평가](./patrol-acceptance.md)의 반복 순찰 3회와 예외 4회, 누적 F01~F20 평가는 별도 시험이다.
  현재 실행으로 과거 판정을 덮어쓰지 않는다.

## 4. 실패 지점부터 다시 확인하기

| 증상 | 확인과 재현 |
| --- | --- |
| 기준 코드·지도 없음 | 기준 커밋과 위 데이터 경로를 확인하고 `--full --check`를 다시 실행한다. 지도를 임의로 생성하거나 금지층을 생략하지 않는다. |
| 빌드나 기체 지지 판정 불일치 | `bash firmware/hn_control/test/verify_runtime.sh --contracts --arm`으로 [고장 인계](./firmware-system-acceptance.md#제어권과-고장-처리)와 [방향 반전](./patrol-scenarios.md#기능별-시험-선택)을 재현한다. |
| 위치 상실 후 진행이 멈춤 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m42 mismatch`는 보류가 기대 결과다. `recover`는 위치와 경로를 차례로 승인해야 성공한다. |
| 단일 다리 진단·패키지 문제 | `bash tools/hn_sim/observer/verify_sim.sh "$(mktemp -d)/observer"`로 [수신 시험](./l3-receiver.md#pcbar7-수신-회귀)을 분리한다. 과거 버스 기록이 없으면 합성 입력만 확인한다. |
| ROS 발행자 충돌·기한 만료 | 전용 도메인과 초기화된 셸에서 다시 실행한다. `web.log`의 최초 차단 사유와 마지막 수락·확인 순번을 대조한다. 실패 기록은 유지한다. |

### 로컬 관제 실습

~~~bash
ROS_DOMAIN_ID=61 bash ros_pkgs/hn_patrol/sim/run.sh --m42 --serve
~~~

다른 시험이 끝난 뒤 [로컬 관제](http://127.0.0.1:8842/)에 접속한다. 조종권을 요청하고 경로와 귀환 구간을 확인한 뒤 승인한다.
대기열에 등록하고 자동 실행을 켠다. 보류 후에는 정지 관측을 확인한다. 수동 입력을 해제하면 남은 경로를 다시 검토한다.
이 모드에서는 위치 상실을 강제로 주입하지 않는다. 종료할 때는 먼저 관제에서 정지하고 실행 터미널에서 Ctrl+C를 누른다.

실행 기록은 로컬에 보관한다. 개인 배포 설정은 `runtime/cloud/profiles/*.local.toml`로 관리한다.
커밋 전 `git status --short`에서 계정 DB·인증서·사건 영상과 로컬 설정이 포함되지 않았는지 확인한다.
지도와 원본 버스 기록, 가중치, DB, 빌드 결과는 [저장소 정책](../development/repository-policy.md)을 따른다.

## 어떤 결과를 신뢰할 수 있는가

[공통 실행기](../../tools/verify_sim.py)의 `--full`이 새 작업 폴더에서 빌드와 시험을 시작한다.
각 단계가 끝날 때 입력과 결과 파일의 해시를 기록한다. 마지막에 통합 순찰을 원시 기록부터 다시 계산하고 시험 중 파일이 바뀌지 않았는지 확인한다.
펌웨어와 순찰을 독립적으로 빌드하므로 두 빌드에서 같아야 할 구성 요소를 직접 대조한다.

| 검증 대상 | 통과 조건 |
| --- | --- |
| 코드와 입력 | 시작과 종료 시점의 소스, 기준 인터페이스 `44c6847`, 실행 파일, 가상 기체·지형과 정책 입력이 일치한다. |
| 가상 MCU | 펌웨어와 순찰 빌드의 MCU 객체 12개, 관절 한계 헤더, 일반·계측 빌드의 출력 10개를 대조한다. Cortex-M4 결과 16개는 두 호스트 빌드의 바이트와 일치해야 한다. |
| 순찰 3건 | 임무·제어 세션이 중복되지 않아야 한다. 지도·금지 마스크·지형 제한층과 요청·상태·명령·모터 응답·물리 기록을 재생한 결과가 저장된 판정과 일치해야 한다. |
| 재기동 | 시나리오별로 닫힌 SQLite DB의 사본을 두 번 연다. 이전 요청의 응답은 보존하고 활성 목표와 이동 권한은 복원하지 않는다. |
| 수신 전용 | PCBA·R7 네 다리씩 총 8개 구성의 Cortex-M4 관측값, 진단 CSV, DMA와 IF-12 기록을 대조한다. 선택한 L3에서도 동일한 위치 복구 입력을 사용한다. 송신과 재출발 허가는 0건이어야 한다. |
| 관제와 위치 | 로컬 MOCK 관제에서 역할·만료·회수·재연결을 검사한다. 캠퍼스 3 m 스캔의 독립 탐색 결과만으로 위치를 확정하거나 이동을 허용하지 않는다. |

[원시 재생](../../tools/hn_sim/replay/replay.py)은 새로 빌드한 계측 MCU와 MuJoCo를 사용한다.
기존 [정상 순찰 검사](../../ros_pkgs/hn_gateway/sim/audits/patrol_audit.py)와 [위치 예외 검사](../../ros_pkgs/hn_gateway/sim/audits/recovery_audit.py)를 재사용한다.
JSON 중복 키, 무한대, 숫자와 참·거짓의 혼동, 중복 물리 배열, 누락되거나 교체된 기록은 거부한다.
보류가 기대되는 `mismatch`의 결과는 `HELD`여야 한다. 임무 완료로 집계하지 않는다.

## 임무별 12축 기록과 재생

[SIM 기록기](../../ros_pkgs/hn_patrol/sim/sim_records/joint_recorder.py)는 명령을 보낼 때의 임무 ID와 20 ms 주기를 함께 저장한다.
제어 루프는 표본을 대기열에 넣고, 별도 스레드가 `patrol.db` 옆의 `patrol.db.joints.sqlite3`에 쓴다.
대기열이 가득 차면 제어를 기다리게 하지 않고 누락을 `dropped`에 기록한다. 누락이 있으면 종료 시 검증에 실패한다.

| 조회 경로 | 결과 |
| --- | --- |
| `GET /api/report/{run_id}` | `blackbox`에 마지막 표본, 전체·응답 확인 주기 수, 누락 수와 기록 종료 여부를 담는다. 관절 기록을 읽을 수 없으면 `blackbox`는 `null`이고 임무 보고서는 유지된다. |
| `GET /api/report/{run_id}/joints/{step}` | 해당 임무의 정확한 SIM 주기를 `frame`으로 돌려준다. 빈 주기는 `null`로 남기며, 존재하지 않는 임무는 `NO_RUN`으로 거부한다. |

[조회 모듈](../../ros_pkgs/hn_patrol/hn_patrol/blackbox.py)에서 `sim_ms`는 시뮬레이션 시작부터 `step × 20`이다.
축별 `target_rad`는 가상 GO 모터가 해석한 목표각이다. 비활성 축은 `null`이다.
같은 주기의 IF-12 응답 5개와 세션을 확인해야 `position_rad`, `velocity_rad_s`, `torque_nm`을 표시한다.
확인하지 못하면 `feedback_valid=false`이고 세 값 모두 `null`이다.

세 시나리오 모두 관절 파일의 해시를 확인한다. 두 임무가 성공하는 `patrol`에서는 임무마다 한 번의 읽기 트랜잭션으로
표본을 순서대로 읽으며 `ticks.jsonl`의 임무·시도·단계와 `bus.jsonl.gz`에서 다시 해석한 목표·응답을 대조한다.
모든 표본이 일치하고 `sealed=true`, `dropped=0`, `frames=confirmed_frames`여야 통과한다.
임무가 없는 대기 주기는 관절 표본 수에서 제외한다. 이 검사는 실물 관절의 동작이나 기체 지지를 보증하지 않는다.

## 실행과 결과 확인

저장소 루트에서 관절 기록과 재생 로직만 확인할 때는 작은 시험용 DB와 모의 주기를 사용한다.
원시 기록은 [전체 검사](#전체-검사-실행하기)에서 대조한다.

~~~bash
PYTHONPATH=ros_pkgs/hn_patrol:ros_pkgs/hn_patrol/sim:tools python3 -B -m pytest -q -p no:cacheprovider \
  ros_pkgs/hn_patrol/test/test_blackbox.py tools/test/test_replay.py
~~~

`--full` 실행 종료 시 출력되는 `Summary SHA-256`을 별도로 보관한다. 이후에는 보관한 값으로 [읽기 전용 검사](../../tools/hn_sim/replay/manifest.py)를 실행할 수 있다.
이 검사는 Python 3.11 이상에서 기록 파일의 무결성을 확인한다. 보관된 실행 파일은 호출하지 않는다.
해시 자체가 배포자나 파일의 출처를 인증하지는 않는다.
`run`은 통합 시험 결과 디렉터리다. `expected`에는 최초 실행 때 보관한 값을 넣는다.

~~~bash
python3 -IB tools/hn_sim/replay/manifest.py "$run" --sha256 "$expected"
~~~

| 파일 또는 필드 | 해석 |
| --- | --- |
| `sources.json` | 기준 커밋과 실제 작업 트리의 소스 해시다. 커밋 전의 새 코드와 삭제된 경로도 기록합니다. |
| `evidence.json` | 대조한 기록의 상대 경로와 해시다. 보관할 때 `summary.json`과 이 목록의 파일들을 같은 구조로 유지한다. |
| `summary.json`의 `checks_passed` | 선택한 시험 절차가 끝났고 기대한 성공과 차단을 확인했다. 중단·실패 시 거짓이며 `current`가 해당 단계를 가리킨다. |
| `cases`, `safety`, `receiver`, 선택한 `l3` | 순찰별 실행 ID·주기·응답 수·원본 해시, 기체 지지와 별도 수신기의 결과다. 동일 응답을 다시 읽은 수는 순찰 응답 수에 더하지 않는다. |
| `features`, `feature_counts` | 이번 인수 시나리오에서 F01~F20별로 확인한 동작과 남은 조건이다. |
| `acceptance`, `hardware_approved`, `policy_approved` | 전체 인수와 실기·정책 승인 여부다. 기대한 안전 실패를 정확히 재현해도 승인을 부여하지 않는다. |
