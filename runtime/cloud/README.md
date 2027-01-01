<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HYPER 한 대의 클라우드 관제 시험

노트북 웹과 가상 기체가 각각 같은 클라우드 서버로 연결한다. 현장에서는 기체 옆의 휴대폰이 인터넷을 제공할 수 있다. 노트북은 학교나 집의 인터넷을 써도 된다. 두 장치 모두 서버에 도달할 수 있어야 한다. 현장 핫스팟에서 포트를 열거나 기체 IP를 관제자에게 전달할 필요가 없다.

~~~text
노트북 웹 ── HTTPS + WSS /v1/operator ──▶ 클라우드 중계 서버 ◀── WSS /v1/robot ── 가상 기체
  운영자 키                               인증과 메시지 전달                    장치 키
  지도·키보드·임무·기록                                                         Gateway → Patrol → SQLite
~~~

**검증 범위는 합성 지도와 MOCK 한 대다.** 이 실행에는 ROS 2, Nav2, 실제 카메라, CAN 및 모터 통신이 없다. 실물 이동 승인을 내리는 기능도 없다. 기체의 기존 로컬 HTTP 서버를 외부로 열지 않는다.

## 개발 PC 한 대에서 실행

저장소 루트에서 Python 3.11 이상과 OpenSSL을 사용한다. 기존 가상환경에 아래 모듈이 있으면 설치 단계는 생략한다.

~~~bash
python3 -m venv /tmp/hn-cloud-env
source /tmp/hn-cloud-env/bin/activate
python -m pip install -r runtime/cloud/requirements.txt numpy scipy Pillow PyYAML
python runtime/cloud/demo.py
~~~

1. 터미널에 `relay connected`가 표시되면 [로컬 HTTPS 화면](https://127.0.0.1:9443/)을 연다. 포트는 `--port`로 바꿀 수 있다.
2. 한 번 실행할 때마다 로컬 전용 자체 서명 인증서가 만들어진다. 브라우저가 경고하면 주소와 터미널에 표시된 인증서의 지문을 대조한다. 지문은 `openssl x509 -in <인증서 경로> -noout -fingerprint -sha256`으로 확인한다. 클라우드에는 신뢰 체인이 유효한 인증서를 사용한다.
3. 터미널에 표시된 운영자 키 파일의 내용을 로그인 화면에 입력한다. 조종권을 요청하고 이름을 확인한다. 조종 탭에서 **조종 준비**를 누른 뒤 W/S로 전후진, A/D로 좌우 이동, Z/X로 회전한다.
4. 키를 놓으면 가상 기체의 속도가 0으로 돌아간다. 순찰 탭에서 임무를 시작한 뒤 로그아웃하면 실행은 보류된다. 다시 로그인하고 상태와 남은 임무를 확인한다.
5. Ctrl+C로 끝내면 임시 키, 인증서, 모의 DB가 삭제된다. 장기 보관 시험에는 아래 분리 실행을 사용한다.

## 클라우드 서버와 가상 기체를 분리해 실행

중계 서버에는 Python과 `requirements.txt`의 패키지만 설치한다. 저장소 루트에서 아래 파일만 묶어 디렉터리 구조를 유지한 채 옮길 수 있다.

~~~bash
mkdir -p artifacts
tar -czf artifacts/hypernova-relay.tar.gz \
  NOTICE LICENSES/Apache-2.0.txt LICENSES/CC-BY-4.0.txt \
  runtime/cloud/{README.md,requirements.txt,common.py,relay.py,static/cloud.js,static/cloud.css} \
  ros_pkgs/hn_gateway/hn_gateway/static/{index.html,style.css,app.js,map.js,scene.js}
~~~

**서버**에서 장치 키와 운영자 키를 각각 `openssl rand -hex 32`로 생성해 별도 비밀 파일로 관리한다. 권한을 서비스 계정으로 제한한다. 장치 키는 가상 기체에만, 운영자 키는 관제자에게만 각각 안전하게 제공한다. 키와 TLS 개인 키는 저장소와 배포 묶음에서 제외한다. 키 교체 시 중계기를 재시작한다.

아래는 단일 서버 프로세스 예시다. `BIND_ADDRESS`에는 서버가 수신할 내부 IP를, `CONSOLE_ORIGIN`에는 브라우저의 정확한 HTTPS 출처를 지정한다. 예를 들어 외부 TCP 443을 내부 9443에 그대로 전달한다면 출처는 `https://console.example.org`다. 경로와 끝 슬래시는 제외한다. TLS는 중계기에서 종료하고 원래 Host를 유지한다. 기본 수신 주소는 `127.0.0.1`이다.

~~~bash
python -m pip install -r runtime/cloud/requirements.txt
python runtime/cloud/relay.py --host "${BIND_ADDRESS:?}" --port 9443 \
  --origin "${CONSOLE_ORIGIN:?}" \
  --cert /run/secrets/fullchain.pem --key /run/secrets/privkey.pem \
  --device-key-file /run/secrets/device --operator-key-file /run/secrets/operator
~~~

**가상 기체**에서는 전체 저장소와 개발 PC의 Python 의존성을 사용한다. `CONSOLE_HOST`는 위 출처의 호스트와 필요한 경우 포트를 포함한다. 전용 인증기관을 사용하면 `--ca`로 해당 PEM 파일을 지정한다. 접속 URL에는 인증 정보를 넣지 않는다.

~~~bash
python runtime/cloud/robot.py --url "wss://${CONSOLE_HOST:?}/v1/robot" \
  --device-key-file /run/secrets/device --data-dir "$HOME/.local/state/hn-cloud-mock"
~~~

**노트북**에서는 `CONSOLE_ORIGIN`을 연다. 동일한 키를 가진 두 번째 탭도 활성 관제 세션을 가로챌 수 없다. 모의 시험의 운영자 이름은 인계 기록용이다. 현재는 운영자 키 한 개를 사용한다. 공개 운영에 필요한 개인별 계정과 권한 회수, 접속 제한과 감사 기록, 이벤트 전후 영상 보관은 이 시험에서 다루지 않는다.

## 통신 계약과 단절 처리

- 장치가 TLS 인증서를 검증하고 Bearer 장치 키로 접속해 `MOCK`을 알린다. 운영자 소켓은 허용한 웹 출처와 최초 로그인 메시지를 확인한다. 로그인과 조종권 획득은 별개다. 한 번 로그인하면 최대 8시간 연결할 수 있다.
- 웹 어댑터는 `type=rpc`, 증가하는 `id`, 업무 이름 `op`, 게이트웨이 조종권 `token`, 입력 `body`를 보낸다. 중계기는 연결별 `session`을 부여하고 같은 세션의 응답만 전달한다. 응답에는 같은 `id`와 `result` 또는 `status`와 `error`가 들어간다. 허용 업무는 [공통 목록](common.py), 업무별 권한·판본 검사는 기체의 Gateway가 담당한다. `inject`는 가상 고장 시험용이다.
- 기체는 상태 응답에 발급 시각을 기록한 티켓을 붙인다. 수동 입력은 티켓 발급 후 200 ms, 조종권은 1.5초 안에 갱신해야 한다. 기체의 단조 시계를 사용한다. 웹 요청의 왕복 지연도 이 시간에 포함된다. 상태 조회나 중계기의 WebSocket ping은 조종권을 연장하지 않는다.
- 연결 종료를 인지하면 기체가 조종권을 회수한다. 조용히 끊긴 경우에도 기체의 주기적 검사로 입력과 권한이 만료된다. 기체 프로그램은 서버에 다시 접속하지만 웹은 재로그인과 새 조종권 요청이 필요하다. 진행하던 임무는 직접 재개해야 한다. 통신 단절 중에는 관제 화면이 실제 정지를 확인할 수 없다.
- 임무, 사건, 보고서의 원본은 기체의 `cloud-mock.sqlite3`에 둔다. 중계기는 명령을 저장하거나 재전송하지 않는다. 응답이 유실된 명령은 이미 적용됐을 수 있으므로 다시 연결한 뒤 기체 상태와 이력을 확인한다.

## 회귀 시험

~~~bash
python runtime/cloud/test_link.py
~~~

임시 인증서와 루프백 포트를 사용한다. 인증과 중복 접속 거부, 입력과 조종권 만료, 순찰 중 웹 단절, 중계 프로세스 강제 종료와 재기동, 허용 목록 외 요청과 REAL 선언 거부, 중복 요청과 기체 연결 종료를 검사한다. 실제 이동통신망의 지연이나 실물 정지 성능은 측정하지 않는다.
