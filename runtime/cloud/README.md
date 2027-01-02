<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HYPER 한 대의 계정 기반 관제와 사건 영상

노트북과 가상 기체는 서로 다른 네트워크에서 같은 서버에 접속할 수 있다. 기체는 현장 핫스팟을 통해 먼저 연결한다. 기체의 IP 공개나 핫스팟 포트 개방은 필요하지 않다.

~~~text
노트북 웹 ── WSS /v1/operator ──▶ 관제 서버 ◀── WSS /v1/robot ── 가상 기체
계정·역할                         인증·중계                       Gateway → Patrol → SQLite
영상 재생 ── HTTPS GET ─────────▶ 영상 보관함 ◀── HTTPS PUT ─────── 사건별 전송 대기열
~~~

기본 `MOCK`은 합성 지도 한 대를 자체 실행한다. 선택형 `SIM`은 같은 호스트에서 실행 중인 M36·M42의 ROS 2, Nav2, MuJoCo, 12축 모의 펌웨어에 연결한다. 두 모드 모두 실물 구동을 지원하지 않는다. 영상 왼쪽은 시험 차선과 표적을 투영하는 모의 카메라이고 오른쪽은 해당 실행의 지도다. 전방 표적은 실제 장애물이나 점검 센서 판정의 근거로 쓰지 않는다. 화면의 정지 판정은 가상 기체 관측 결과다.

## 로컬에서 확인하기

저장소 루트에서 Python 3.11 이상, OpenSSL, VP8 인코더가 포함된 FFmpeg와 ffprobe를 사용한다. 기존 가상환경에 필요한 모듈이 있으면 설치 단계는 생략한다.

~~~bash
python3 -m venv /tmp/hn-cloud-env
source /tmp/hn-cloud-env/bin/activate
python -m pip install -r runtime/cloud/requirements.txt numpy scipy Pillow PyYAML
python runtime/cloud/demo.py
~~~

1. `relay connected`가 출력되면 [로컬 관제 화면](https://127.0.0.1:9443/)을 연다. 포트는 `--port`로 바꿀 수 있다. 매번 발급하는 로컬 자체 서명 인증서의 주소와 지문은 `openssl x509 -in <인증서 경로> -noout -fingerprint -sha256`으로 대조한다.
2. 터미널에 표시된 임시 디렉터리에서 계정명과 같은 이름의 파일을 연다. 예를 들어 계정 `operator`의 비밀번호는 그 안의 `operator` 파일에 있다. 세 계정의 임시 비밀번호는 매번 새로 만든다. 웹에 로그인한 뒤 **조종권 요청**을 누른다.
3. 조종 탭에서 **조종 준비**를 누른 뒤 W/S로 전후진, A/D로 좌우 이동, Z/X로 회전한다. 키를 놓고 속도와 정지 상태를 확인한다.
4. 기동 후 5초 이상 지나면 **모의 시험 → 가상 비상정지**를 적용한다. 약 5초와 인코딩·전송 시간 뒤 **사건 영상 → 목록 새로고침**에서 영상을 열고 **발생 시점으로**를 누른다. **다음 점검 이상**은 순찰 중 실제로 가상 점검 지점에 도착해 이상 판정이 기록될 때 촬영한다.
5. 다른 창에서 `observer` 또는 `supervisor`로 로그인해 권한을 확인한다. 감독자가 현재 조종권을 회수하면 운영자 연결이 종료된다. 이후 다시 로그인해도 진행 중이던 임무는 보류된다.
6. Ctrl+C로 데모를 종료하면 임시 계정, 인증서, 임무 DB와 영상이 삭제된다. 재시작 후에도 보존하려면 아래 분리 실행에서 같은 데이터 디렉터리를 사용한다.

## 12축 캠퍼스 SIM 연결

대표 경로는 `bash ros_pkgs/hn_patrol/sim/run.sh --route12 --serve --port 18080`으로 시작한다.
장거리 WSS 시험과 같은 55% 잔량과 선회 우선 설정으로 전정대·도서관 경로 두 건을 검토 대기 상태로 제공한다.
단거리 순찰과 위치 복구는 각각 `--m36 --serve`, `--m42 --serve`로 실행할 수 있다.

전용 HTTP 관제 주소 `http://127.0.0.1:PORT/`가 출력될 때까지 기다린다. 아래 예시는 기존 Gateway 포트가 18080인 경우다.

~~~bash
python -B runtime/cloud/demo.py --port 9443 --sim-port 18080
~~~

출력된 `relay connected`를 확인하고 [노트북 관제 화면](https://127.0.0.1:9443/)에 로그인한다.
기존 `relay.py --mode SIM`과 `robot.py --sim-port 18080`은 계속 `127.0.0.1`에서만 연결된다.
별도 서버에 연결하는 경우 [배포 설정](#배포-설정으로-서버-전환)을 사용한다. 중계기와 어댑터의 모드가 다르면 연결할 수 없다.

- [SIM 어댑터](sim_client.py)는 캠퍼스 지도와 통행 금지층, 지도 판본, 통합 SIM 표식, 12축 응답을 확인한다. 원래 Gateway가 계속 티켓, 조종권, 명령 유효성 및 정지 여부를 판정한다. 외부 세션에는 별도의 토큰을 발급한다. 브라우저의 티켓과 카메라 프레임 번호를 갱신하거나 명령을 재시도하지 않는다.
- SIM에서 WSS 요청은 세션별 순번과 역할을 먼저 검사한다. 상태·사건 조회는 두 작업자가 처리하고 일반 명령은 접수 순서대로 실행한다. 두 대기열의 한도는 각각 16건이다. 응답은 요청 ID로 대응시킨다. 대기열이 가득 차면 새 일반 요청에 503을 반환한다.
- [보고서 조회](test/test_report_transfer.py)는 별도 대기열에 최대 4건까지 받는다. 파일 DB는 독립 프로세스가 읽기 전용 SQLite 트랜잭션에서 실행·이벤트·경로·표본을 함께 읽고 JSON으로 만든다. Gateway의 제어 루프는 조회 대상과 세션을 확인한다. 보고서 조회 시간 초과는 조종권이나 연결을 해제하지 않는다.
- WSS `report`는 32 KiB 이하면 기존 응답을 보낸다. 큰 보고서는 같은 로그인과 실행 ID에 묶인 스냅샷에서 32 KiB씩 보낸다. 다음 `report_part`에는 `run_id`, `snapshot`과 다음 바이트 `offset`을 넣는다. 브라우저는 순서와 전체 길이를 확인한 뒤 한 번에 해석한다. 상한은 보고서당 32 MiB, 동시 4개, 로그인당 1개다. 30초 동안 다음 요청이 없거나 로그아웃하면 이어받을 수 없다.
- STOP·키 해제·조종권 반납 및 회수는 일반 대기열을 거치지 않는다. 유효한 키 해제는 대기 중인 수동 입력만 취소하고, 정지·반납·회수는 이전 조작 요청을 취소한다. 이미 전달된 명령은 Gateway가 티켓·순번·권한을 다시 검사한다. 정지 접수와 실제 정지 확인은 구별한다.
- 녹화용 상태 조회가 일시적으로 실패하면 누락된 프레임을 채워 넣지 않고 다음 조회를 진행한다. 지도나 기동 세션이 바뀌면 연결을 중단한다. 명령 결과가 불명확하면 자동 재전송하지 않는다. [로컬 지연·단절 회귀시험](test/test_sim_link.py)에서 이 경계를 확인한다.
- 로그인, 지도·상태·사건·보고서 조회, 임무 관리, 키보드 조종, 복구 승인, 감독자 회수 경로를 사용한다. SIM 고장 주입과 현장 충전 승인은 원격에서 제공하지 않는다. 관찰자와 감독자는 카메라 상태와 저장된 사건 영상을 볼 수 있다. 두 역할에는 조종 탭을 숨기고 실시간 영상은 전송하지 않는다. WSS 상태 응답의 `camera`는 `null`이다.
- 로컬 HTTP 서버는 계정 인증을 거치지 않는 기존 시험용 진입점이다. 신뢰하는 단일 시험 호스트에서만 실행하고 외부로 포트를 전달하지 않는다. 한 로컬 운영자가 이미 조종권을 보유하면 원격 조종권 요청도 거부된다. SIM 프로세스가 교체되면 어댑터를 다시 시작한다.
- Firefox와 geckodriver가 설치된 환경에서 아래 선택 시험은 임시 관찰자로 로그인해 캠퍼스 지도, 12축 표시, 모의 시각 갱신과 권한별 화면을 확인하고 로그아웃한다. `DEMO_DIR`에는 데모가 출력한 임시 계정 디렉터리를 지정한다. 설치 위치가 다르면 `--firefox`, `--driver`로 실행 파일 경로를 전달한다.

~~~bash
python -B runtime/cloud/test/check_sim_browser.py --origin https://127.0.0.1:9443 --credentials "${DEMO_DIR:?}"
~~~

같은 명령에 `--operator`를 붙이면 Firefox가 임시 운영자 계정으로 조종권을 요청하고 가상 기체를 전진시킨다. 다른 운영자와 대기 임무가 없는 새 캠퍼스 SIM에서만 실행한다. W 키를 누르고 있을 때 적용 명령과 모의 보행을 확인한 뒤 키 해제, 다른 탭으로 전환, 새로고침 후 재로그인을 차례로 시험한다. 매번 12축 응답, 정지·지지, 이동 허가 해제와 새 준비 없이 누른 W 키의 차단을 확인한다. 재로그인 후에는 조종권도 없어야 한다. 이 시험 뒤에는 연결 상실로 주행이 잠기므로 다음 주행 전에 SIM을 다시 시작한다. `--output 경로.json`으로 각 구간의 화면 관측값을 저장할 수 있다.

지연 회선 시험은 독립적인 로컬 MOCK과 임시 TLS 인증서를 사용한다. Firefox에서 W 키 해제와 W를 누른 채 운용 정지를 각각 시험한다. 이어서 전진 중 관찰자가 5,306건의 표본이 담긴 보고서를 내려받을 때 각 링크를 3 Mbit/s로 제한하고 왕복 지연을 평균 150 ms로 설정한다. 전송 시간은 별도로 더해진다. W를 계속 누른 상태에서 이동 명령 만료, 운용 정지 처리, 조종권 반납과 보고서 수신 진행을 확인한다. `slow_link.command_zero_ms`는 회선이 느려진 시점부터 MOCK 명령이 0이 될 때까지 걸린 시간이다. 이 시험은 실물 제동 거리나 저속 회선에서의 연속 조종 성능을 보증하지 않는다.

~~~bash
python -B runtime/cloud/test/check_delayed_browser.py --output /tmp/hn-delayed.json
~~~

## 계정과 권한

| 역할 | 상태·사건·보고서·저장 영상 조회 | 임무 변경·조종·모의 시험 | 활성 조종권 회수 |
| --- | --- | --- | --- |
| 관찰자 `observer` | 가능 | 불가 | 불가 |
| 운영자 `operator` | 가능 | 조종권을 획득한 뒤 가능 | 자신의 조종권 반납 |
| 감독자 `supervisor` | 가능 | 불가 | 확인한 조종권 한 건만 회수 |

서버와 기체에서 [역할별 요청 목록](common.py)을 검사한다. 로그인은 최대 8시간이며, 동시 연결은 총 8개, 활성 기체와 연결된 운영자 화면은 한 개로 제한한다. 실제 임무의 운영자 이름은 인증된 계정에서 가져온다. 감독자가 본 조종권이 이미 바뀌었다면 회수 요청은 거절된다. 회수 후 계정 사용까지 막으려면 관리자가 계정을 비활성화한다.

관리 작업은 서버의 로컬 CLI에서만 수행한다. 아래는 분리 실행의 계정 관리 예시다. 비밀번호는 프롬프트에 입력한다. 12~256자의 표시 가능한 문자를 쓰고, 자동화 시에는 접근을 제한한 파일을 `--password-file`로 전달할 수 있다.

~~~bash
SERVER_DIR="$HOME/.local/state/hn-cloud-server"
DB="$SERVER_DIR/accounts.sqlite3"
python runtime/cloud/accounts.py --db "$DB" add patrol01 operator
python runtime/cloud/accounts.py --db "$DB" add watch01 observer
python runtime/cloud/accounts.py --db "$DB" add lead01 supervisor
python runtime/cloud/accounts.py --db "$DB" list
~~~

~~~bash
python runtime/cloud/accounts.py --db "$DB" role watch01 supervisor
python runtime/cloud/accounts.py --db "$DB" password patrol01
python runtime/cloud/accounts.py --db "$DB" disable patrol01
python runtime/cloud/accounts.py --db "$DB" enable patrol01
python runtime/cloud/accounts.py --db "$DB" audit
~~~

- 계정 DB는 계정별 무작위 salt와 scrypt 해시를 보관한다. 로그인에 연속 5회 실패하면 해당 계정은 30초간 재시도가 제한된다.
- 역할·비밀번호 변경, 비활성화는 기존 세션과 영상 접근을 무효화한다. 다시 활성화해도 이전 세션은 복원되지 않는다. 중계기는 요청 시점과 250 ms 간격으로 계정 유효성을 검사한다.
- 감사 기록에는 계정 변경, 등록 계정의 인증 결과, 권한 거부, 주요 업무 요청, 조종권 회수와 영상 열람을 남긴다. 요청 기록은 실행 성공을 의미하지 않는다. 실제 처리 결과는 기체의 임무와 사건 이력에서 확인한다.

## 영상 보관과 전송

[녹화기](recorder.py)는 MOCK의 20 Hz 관측 또는 SIM의 익명 상태 조회로 수신한 RGB 프레임을 메모리에 순환 보관한다. SIM은 초당 최대 10회 조회하고 이미 본 프레임, 만료된 프레임과 해시가 일치하지 않는 프레임을 제외한다. 점검 이상, 경보, 판정 불명, 모의 비상정지와 안전 보류 등 기록 대상 사건이 발생하면 별도 스레드에서 전후 각 5초를 480×270, 5 fps WebM/VP8로 인코딩한다. 전체 구간은 사건 프레임을 포함해 51프레임이며 재생 시간은 10.2초다. 기동 직후나 누락이 있는 경우 실제 확보한 구간과 누락 여부를 표시한다. 내부 결손에는 누락 안내 화면이 들어간다.

- SIM 영상은 `sim-clip-outbox`와 `sim-clips.sqlite3`에 구분해 저장한다. 사건 번호는 SIM Gateway의 실행별 이벤트 스트림에 속한다. 전송이 끊겨도 로컬 SIM 관측과 녹화가 이어진다. 로컬 어댑터가 종료된 동안 수신하지 못한 프레임은 복구할 수 없다.

- 기체는 완성본과 메타데이터를 `clip-outbox`에 저장하고 별도 HTTPS 연결로 `PUT /v1/clips/{id}`에 전송한다. 장치 키를 검증하고 파일 크기, 형식 표식, 시각 정보, SHA-256을 대조한다. 서버는 메타데이터와 영상을 `clips.sqlite3`에 함께 커밋한 후 식별자와 해시를 돌려준다. 일치할 때만 기체의 전송 대기본을 삭제한다.
- 연결 단절이나 응답 유실 시 재시도한다. 완성되어 대기 중인 파일은 기체 프로세스가 재시작돼도 다시 전송한다. 같은 파일 재전송은 중복 저장하지 않는다. 기체 DB 식별자와 사건 순번을 함께 사용한다. 강제 종료 당시 메모리에만 있던 프레임과 미완성 녹화는 복구할 수 없다.
- 로그인 세션별 영상 토큰으로 `GET /v1/clips`와 `GET /v1/clips/{id}`를 사용한다. 기체가 오프라인이어도 서버에 다시 로그인해 저장 영상을 볼 수 있다. 조종 중 보관함을 열면 수동 입력을 해제한다. 영상 조회가 자동 임무를 일시정지시키지는 않는다.
- 시험 한도는 기체 대기본 64건, 파일당 8 MiB, 서버 영상 합계 256 MiB 또는 1,000건이다. 서버가 가득 차면 기존 영상을 유지하고 새 업로드를 거절한다. 기체 대기열이나 인코더가 포화되면 새 녹화가 누락될 수 있으며 로그에 남는다. 자동 삭제 주기는 설정하지 않았다.

## 배포 설정으로 서버 전환

세라프와 클라우드 모두 [같은 실행 파일](deploy.py)과 웹 화면을 사용한다. 양쪽에 같은 TOML 설정을 두고 서버는 `relay`, 가상 기체는 `robot`으로 실행한다.
아래 주소와 포트는 **가상의 예시**다. 세라프에서 서비스 실행, 접속 경로와 실행 시간, 영구 저장소 사용이 허용되는지 먼저 확인한다.

| 예시 | 노트북과 기체가 접속하는 `origin` | 중계기의 `bind`와 `port` | 가정한 연결 방식 |
| --- | --- | --- | --- |
| [세라프](profiles/seraph.toml) | `https://patrol-seraph.example.org:18443` | `127.0.0.1:9443` | 같은 호스트에 관리자가 허용한 TLS 전달 경로가 있는 경우 |
| [클라우드](profiles/cloud.toml) | `https://patrol.example.org` | `0.0.0.0:9443` | 외부 TCP 443을 내부 9443으로 전달하는 경우 |

1. 예시를 저장소 밖으로 복사해 실제 주소와 파일 경로를 기입한다. 상대 경로는 TOML이 있는 폴더 기준이다. 설정에 키 원문이나 비밀번호를 넣지 않는다.
2. `origin`은 소문자 HTTPS 주소로 작성한다. 기본 443, 경로와 끝 슬래시는 생략한다. 브라우저는 현재 출처를 사용하고 어댑터는 같은 주소에서 `/v1/robot`과 `/v1/clips`를 만든다.
   중계기까지 TLS와 원래 Host, WebSocket 업그레이드, HTTPS PUT·GET을 보존해야 한다. HTTP로만 전달하는 프록시나 하위 경로 배포는 지원하지 않는다.
3. `network = "published"`는 외부 관제 접속을 명시적으로 선택한다. 이 설정은 방화벽이나 포트 전달을 생성하지 않는다. `"loopback"`에서는 양쪽 모두 같은 `127.0.0.1` 주소와 포트를 사용한다.
4. `mode = "SIM"`이면 기체에서 먼저 12축 SIM을 시작한다. `robot.sim_port`는 로컬 Gateway 포트다. 외부에는 관제 중계기만 연결하고 ROS 2와 Gateway는 공개하지 않는다.
   합성 지도로 시험하려면 `mode = "MOCK"`으로 바꾸고 `sim_port`를 제거한다. 두 모드 모두 실물 제어를 지원하지 않는다.
5. 중계기에는 공개 주소에 맞는 인증서 체인과 TLS 개인 키를 둔다. 기체는 시스템 신뢰 저장소를 사용하며 사설 인증기관을 쓸 때만 `robot.ca_file`을 지정한다.
   양쪽의 장치 키 파일에는 같은 난수를 사용한다. TLS 개인 키와 장치 키는 소유자만 읽도록 `chmod 600`을 적용한다. 기체에는 서버 개인 키를 복사하지 않는다.

~~~bash
# 저장소 루트에서 예시 형식만 검사한다. 네트워크와 인증서 파일이 필요 없다.
python3 -B runtime/cloud/deploy.py --config runtime/cloud/profiles/seraph.toml validate
python3 -B runtime/cloud/deploy.py --config runtime/cloud/profiles/cloud.toml validate
~~~

실행 호스트마다 `PROFILE`에 준비한 설정 파일 경로를 지정한다. 아래에서 `--check`는 해당 역할의 키·TLS 설정 로딩과 저장 경로를 검사한다.
소켓을 열거나 DB를 생성하지 않는다. 인증서의 호스트명과 신뢰 체인, 실제 도달 가능 여부는 연결할 때 확인한다.

~~~bash
# 서버. 최초 실행 전 relay.data_dir 아래 accounts.sqlite3에 계정을 등록한다.
python3 -B runtime/cloud/deploy.py --config "${PROFILE:?}" relay --check
python3 -B runtime/cloud/deploy.py --config "${PROFILE:?}" relay
~~~

~~~bash
# 가상 기체. SIM은 이 호스트에서 실행 중인 Gateway가 필요하다.
python3 -B runtime/cloud/deploy.py --config "${PROFILE:?}" robot --check
python3 -B runtime/cloud/deploy.py --config "${PROFILE:?}" robot
~~~

전환할 때는 임무를 보류하고 정지와 조종권 반납을 확인한 뒤 기존 두 프로세스를 종료한다.
새 설정으로 두 프로세스를 다시 시작하고 노트북에서 새 `origin`으로 로그인한다. 이전 제어 권한은 승계되지 않는다.
예시는 환경별 저장 경로를 분리한다. 기존 계정·감사 이력과 사건 영상을 유지하려면 서버를 중지한 상태에서 `relay.data_dir`을 백업하고 새 호스트에 복원한다.
기체의 임무 DB와 영상 전송 대기열은 기체에 남는다. 동일한 서비스로 이전하는 경우에만 기존 기체 저장 경로를 재사용하고 미전송 영상의 목적지를 확인한다.

## 서버와 가상 기체 분리 실행

서버에는 Python과 `requirements.txt`의 패키지만 설치한다. 아래 Bash 명령은 서버용 소스와 웹 파일만 묶는다. 계정 DB, 장치 키, 영상과 개인 키는 포함하지 않는다.

~~~bash
mkdir -p artifacts
tar -czf artifacts/hypernova-relay.tar.gz \
  NOTICE LICENSES/Apache-2.0.txt LICENSES/CC-BY-4.0.txt \
  runtime/cloud/{README.md,requirements.txt,common.py,accounts.py,archive.py,relay.py,deploy.py,static/cloud.js,static/cloud.css} \
  runtime/cloud/profiles/{seraph,cloud}.toml \
  ros_pkgs/hn_gateway/hn_gateway/static/{index.html,style.css,app.js,map.js,scene.js}
~~~

**서버**에서 위 CLI로 계정을 먼저 등록한다. 기존 단일 운영자 키 로그인은 지원하지 않는다. 장치 키는 `openssl rand -hex 32`로 생성해 서버와 가상 기체의 보호된 비밀 파일에만 둔다. 서비스 계정으로 디렉터리 접근을 제한하고 키 교체 시 양쪽을 재시작한다.

`BIND_ADDRESS`에는 서버의 수신 IP를, `CONSOLE_ORIGIN`에는 경로와 끝 슬래시가 없는 브라우저 HTTPS 출처를 지정한다. 외부 TCP 443을 내부 9443에 그대로 전달한다면 출처는 `https://console.example.org`처럼 쓴다. TLS는 서버에서 종료하고 원래 Host를 유지한다. 기본 수신 주소는 `127.0.0.1`이다.

~~~bash
python -m pip install -r runtime/cloud/requirements.txt
python runtime/cloud/relay.py --host "${BIND_ADDRESS:?}" --port 9443 \
  --origin "${CONSOLE_ORIGIN:?}" --data-dir "${SERVER_DIR:?}" \
  --cert /run/secrets/fullchain.pem --key /run/secrets/privkey.pem \
  --device-key-file /run/secrets/device
~~~

**가상 기체**에서는 전체 저장소와 개발 PC의 의존성을 사용한다. `CONSOLE_HOST`는 위 출처의 호스트와 필요한 경우 포트를 포함한다. 전용 인증기관을 사용하면 `--ca`로 해당 PEM 파일을 지정한다.

~~~bash
python runtime/cloud/robot.py --url "wss://${CONSOLE_HOST:?}/v1/robot" \
  --device-key-file /run/secrets/device --data-dir "$HOME/.local/state/hn-cloud-mock"
~~~

## 제어 연결과 회귀 시험

- 기체는 서버 인증서를 검증하고 장치 키로 로그인해 선택한 `MOCK` 또는 `SIM`을 알린다. 운영자 소켓은 웹 출처와 최초 로그인 메시지를 검사한다. 요청은 증가하는 `id`, 업무 이름 `op`, 조종권 `token`, 입력 `body`를 포함한다. 중계기는 연결별 `session`을 부여하고 해당 세션의 응답만 전달한다.
- 기체가 발급한 상태 티켓을 기준으로 수동 입력은 200 ms, 조종권은 1.5초 안에 갱신해야 한다. 왕복 지연도 이 시간에 포함된다. 상태 조회, 영상 전송이나 WebSocket ping은 조종권을 연장하지 않는다.
- 연결이 끊기면 기체는 입력과 권한을 회수한다. 기체가 서버에 다시 연결돼도 웹에서 재로그인과 새 조종권 요청이 필요하다. 중계기는 제어 명령을 저장하거나 재전송하지 않는다. 응답 유실 시 기체의 상태와 이력을 먼저 확인한다.
- 연결별 일반 미응답 요청 한도는 16건이다. 정지·조종권 회수·반납·키 해제는 종류별로 4건씩 따로 받는다. 해당 한도가 차면 그 요청에만 503을 회신한다. 이미 전송된 요청은 취소할 수 없으며 503이나 응답 지연은 정지 확인이 아니다. [M45 시험 범위](../../docs/architecture/firmware-system-acceptance.md#기동과-제어권)를 참고한다.

~~~bash
python -B -m unittest discover -s runtime/cloud/test -p 'test_*.py' -v
~~~

임시 인증서와 루프백 포트를 사용한다. 실제 이동통신망 지연, 물리 정지 성능, 실카메라 영상 품질, 공개 서비스 보안과 보존 정책은 이 시험 범위에 포함되지 않는다.
