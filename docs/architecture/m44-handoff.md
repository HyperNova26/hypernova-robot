<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# M44 · HYPER v1 시스템 SW와 펌웨어 인수인계

2027-01-02 · 단일 기체 · ROS 2 Jazzy · Fast DDS · [인터페이스 계약](./m38-hyper-contracts.md) · [변경할 코드 찾기](./m39-layer-separation.md)

**현재 판정은 실물 구동 보류다.** 자동 시험은 정상 동작과 의도한 차단을 재현한다.
[F15](./m37-fault-stop.md)는 일부 고장에서 기체 지지에 실패한다. [F16](./m42-position-recovery.md)은 독립 기준점과 스캔이 일치하는 모의 구간에서만 위치를 복구한다.
12축 순찰은 모의 정책 `CampusTrot`을 사용한다. 학습 정책 4999는 관절 한계 때문에 구동 미승인 상태다.

처음 읽을 때는 [한 대의 실행 흐름](./single-robot-patrol.md)과 [현재 시나리오별 결과](./m48-restart-handoff.md)를 먼저 확인한다.
기본 검사는 1절, 캠퍼스 12축 단거리 재현은 2절과 3절을 사용한다. 5절은 M44 당시의 기록이다.

## 1. 첫 실행

저장소 루트에서 실행한다. [공통 실행기](../../tools/verify_sim.py)는 기존 시험을 순서대로 호출한다.
기본 검사는 지도, ROS, GPU, 보드, 이전 실행 기록이 필요 없다. Ubuntu 24.04의 Python 3.12, GCC, Node.js 22 환경에서 확인했다.

~~~bash
sudo apt-get install build-essential python3-pytest python3-numpy python3-scipy python3-pil python3-yaml nodejs
python3 -B tools/verify_sim.py --check
python3 -B tools/verify_sim.py
~~~

- 기본 검사는 합성 지도에서 임무 큐·충전·재개, 위치 승인, 정책과 호스트 경계, 보드별 핀, 고장 판정기와 관제 화면을 확인한다.
  v3 지도 원본을 읽는 충전 시험은 전체 실행에서 수행한다.
- [저장소 CI](../../.github/workflows/sim.yml)는 관련 코드의 PR과 수동 실행에 같은 기본 검사를 사용한다. 원격 지도와 실기 접근 권한이 필요 없다.
- 실행기는 새 작업 경로를 출력한다. 로그는 단계별로 분리한다. `--out`을 지정할 때는 **존재하지 않는 경로**를 사용한다.

## 2. 통합 시험 준비

### 기준 코드

현재 브랜치에는 SW 구현이 있다. 정찬원의 ROS 인터페이스, GO 응답 코덱, Nav2 설정, URDF와 정책 입력은 고정한 Git 객체에서 꺼낸다.
얕은 복제본이나 SW 브랜치만 받은 경우에는 기준 커밋이 없을 수 있다. 아래 확인에 실패하면 전체 이력의 `main`을 받아 다시 확인한다.
SW 브랜치에 `main`을 병합할 필요는 없다.

~~~bash
git cat-file -e '44c6847207db06d232d8eee19bccab473123f815^{commit}' || git fetch origin main
~~~

L3 회로를 읽는 관측기 시험에는 [추가 기준 파일과 교차 도구](./m46-l3-observer.md#로컬-재현)가 필요하다.
`--board L3_SIM`은 순찰 모의 기체의 선택이고, `--full --l3`는 수신·가상 제어 시험을 추가하는 옵션이다.

### 실행 환경

| 구분 | 준비 항목 |
| --- | --- |
| ROS | Ubuntu 24.04, `/opt/ros/jazzy`, colcon, ament, ROS 2 메시지 생성기·gtest, `rmw_fastrtps_cpp`, [Nav2](../../ros_pkgs/hn_patrol/README.md) |
| 펌웨어 | CMake, GCC·G++, binutils, `arm-none-eabi-gcc` 및 ARM binutils와 Newlib, [Unicorn 2.1.4](./m43-device-readiness.md) |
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
[지도 적재](../../ros_pkgs/hn_patrol/README.md)와 [3D 입력 대조](../../ros_pkgs/hn_patrol/test/gait_assets.py)를 참고한다.

## 3. 통합 실행과 판정

### 전정대 단거리부터 재현하기

~~~bash
ROS_DOMAIN_ID=61 bash ros_pkgs/hn_patrol/test/verify_sim.sh --board L3_SIM --m36 patrol
~~~

출력된 작업 경로의 `patrol/`에서 `audit.json`의 기체·정지 판정, `m36.json`의 두 임무 방문·충전 내역과
`restart.json`의 재기동 결과를 확인한다. [관절 기록 조회](./m47-sim-evidence.md#임무별-12축-기록과-재생)에는
`patrol.db`와 같은 실행의 `patrol.db.joints.sqlite3`가 모두 필요하다. 12축 목표와 응답을 다시 계산하려면 원시 버스와 주기 기록도 보존한다.

[조기 귀환과 장거리 시험](./m48-restart-handoff.md#시나리오별-판정)은 별도 실행이다. 단거리 완주로 도서관 왕복을 통과 처리하지 않는다.

### 전체 검사 실행하기

~~~bash
python3 -B tools/verify_sim.py --full --check
run=$(mktemp -d)/hyper
ROS_DOMAIN_ID=61 python3 -B tools/verify_sim.py --full --out "$run"
cat "$run/summary.json"
~~~

`--check`는 도구와 주요 입력의 존재를 확인한다. 실제 빌드, 지도 내용, 통신과 기동 가능 여부는 통합 실행에서 확인한다.
시험은 한 단계가 실패하면 종료하고 해당 로그와 앞 단계 결과를 보존한다.
[M47](./m47-sim-evidence.md)부터 통합 검사에 로컬 관제 권한 시험용 OpenSSL과 원시 재생이 포함된다.
추가로 [L3 교차 빌드 환경](./m46-l3-observer.md)이 있으면 `--full --l3`로 이번 위치 복구 기록을 ARM64에서도 확인할 수 있다.

| 순서 | 결과 위치 | 확인 방법 |
| --- | --- | --- |
| 1 | `quick.log`, `web.log` | 기본 검사와 웹 이벤트 처리 결과를 확인한다. |
| 2 | `ops.json`, `localization.json` | 로컬 관제 역할과 세션 회수, 3 m 스캔의 위치 후보와 이동 차단을 대조한다. |
| 3 | `wss.log`, `crash.json`, `charge.json`, `campus.json` | [M48](./m48-restart-handoff.md)의 중계기·가상 로봇 재접속, 순찰 강제 종료와 수동 충전 후 재개를 확인한다. |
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
- [M41 전체 인수 평가](./m41-final-acceptance.md)의 반복 순찰 3회와 예외 4회, 누적 F01~F20 평가는 별도 시험이다.
  현재 실행으로 과거 판정을 덮어쓰지 않는다.

## 4. 실패 지점부터 다시 확인하기

| 증상 | 확인과 재현 |
| --- | --- |
| 기준 코드·지도 없음 | 기준 커밋과 위 데이터 경로를 확인하고 `--full --check`를 다시 실행한다. 지도를 임의로 생성하거나 금지층을 생략하지 않는다. |
| 빌드나 기체 지지 판정 불일치 | `bash firmware/hn_control/test/verify_runtime.sh --contracts --arm`으로 [고장 인계](./m37-fault-stop.md)와 [방향 반전](./m40-patrol-stability.md)을 재현한다. |
| 위치 상실 후 진행이 멈춤 | `bash ros_pkgs/hn_patrol/test/verify_sim.sh --m42 mismatch`는 보류가 기대 결과다. `recover`는 위치와 경로를 차례로 승인해야 성공한다. |
| 단일 다리 진단·패키지 문제 | `bash tools/m43_sim/verify_sim.sh "$(mktemp -d)/observer"`로 [수신 시험](./m43-device-readiness.md)을 분리한다. 과거 버스 기록이 없으면 합성 입력만 확인한다. |
| ROS 발행자 충돌·기한 만료 | 전용 도메인과 초기화된 셸에서 다시 실행한다. `web.log`의 최초 차단 사유와 마지막 수락·확인 순번을 대조한다. 실패 기록은 유지한다. |

### 로컬 관제 실습

~~~bash
ROS_DOMAIN_ID=61 bash ros_pkgs/hn_patrol/test/verify_sim.sh --m42 --serve
~~~

다른 시험이 끝난 뒤 [로컬 관제](http://127.0.0.1:8842/)에 접속한다. 조종권을 요청하고 경로와 귀환 구간을 확인한 뒤 승인한다.
대기열에 등록하고 자동 실행을 켠다. 보류 후에는 정지 관측을 확인한다. 수동 입력을 해제하면 남은 경로를 다시 검토한다.
이 모드에서는 위치 상실을 강제로 주입하지 않는다. 종료할 때는 먼저 관제에서 정지하고 실행 터미널에서 Ctrl+C를 누른다.

실행 기록은 로컬에 보관한다. 개인 배포 설정은 `runtime/cloud/profiles/*.local.toml`로 관리한다.
커밋 전 `git status --short`에서 계정 DB·인증서·사건 영상과 로컬 설정이 포함되지 않았는지 확인한다.
지도와 원본 버스 기록, 가중치, DB, 빌드 결과는 [저장소 정책](../development/repository-policy.md)을 따른다.

## 5. M44 인수인계 당시 결과

현재 결과는 [M48 시험 기록](./m48-restart-handoff.md)에서 확인한다. 아래는 M44 당시의 기록이다.

기준 커밋 `ba081e8`에 M44 변경분을 적용했다. 개인 설정·Git 이력·지도·ROS 오버레이가 없는 소스 사본에서 기본 검사 279건과 웹 시험 파일 6개가 통과했다.
v3 지도 충전 시험 한 건은 기본 검사에서 제외하고 전체 시험에서 실행했다. GitHub Actions와 같은 검사 명령을 로컬에서 실행했다.

| 새 통합 실행 | 판정 | 20 ms 주기 | 12축 모의 응답 |
| --- | --- | ---: | ---: |
| 위치 복구 | 정지, 위치 확인, 경로 승인 후 W1 재시도와 귀환 완료 | 1,508 | 18,096 |
| 기준점 불일치 | 관측 14회 거부, 승인과 재출발 없이 보류 | 778 | 9,336 |
| 정상 순찰 | 우회·수동 인계, 전정대 점검 세 곳, 두 임무 사이 선충전과 귀환 완료 | 4,775 | 57,300 |

- 세 DB의 재기동 검사 6회에서 이동 권한 복원은 0건이었다. 두 위치 상실 시험 모두 보류 중 0이 아닌 이동 명령은 0건이었다.
- 두 보드의 수신 시험 8개 조합에서 합성 오류 120건을 거부했다. 복구 실행의 응답 18,096건을 별도로 대조했고 모의 장치 방향 송신은 0건이었다.
- 고장 정지 시험 15건 중 지지 실패 9건, 추가 전원·통신 고장 시험 4건에서 지지 실패 4건을 재현했다. 모두 재출발이 차단됐다.
- 순찰·관제 시험 1,844건, 통합 제어 시험 482건, 펌웨어 계약 시험 282건과 웹 시험 30건을 통과했다.
  과거 M13·M16 기록이 필요한 선택 시험 한 건은 통합 실행에서 건너뛰고, 해당 자료를 지정해 시험 파일 13건을 별도로 통과했다.
  시험 집합이 겹치므로 합산하지 않는다.
