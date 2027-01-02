<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# hn_device_protocol · M2 통신 계약 시뮬레이션

2026-12-30 · HYPER v1 한 대 · ROS 2 Jazzy 메시지 · C++17 / C11 · [IF-12 프레임 명세](../../firmware/hn_link/README.md)

이 패키지는 Jetson 쪽에서 12축 관절 명령을 4개 프레임으로 변환하고, STM32 쪽의 조립·수락·적용과 역방향 관측을 메모리에서 검증합니다.
실행 중 ROS 노드나 CAN 소켓을 열지 않습니다. STM32에 코드를 올리거나 모터를 제어하는 기능도 없습니다.

## 재현

저장소 루트에서 실행합니다. Linux, ROS 2 Jazzy와 colcon, ament의 gtest, C11·C++17 컴파일러가 필요합니다.
`arm-none-eabi-gcc`가 있으면 Cortex-M4용 오브젝트 컴파일을 추가로 검사합니다. 없으면 해당 검사만 SKIP으로 표시합니다.

~~~bash
bash ros_pkgs/hn_device_protocol/test/verify_sim.sh
~~~

[검증 스크립트](./test/verify_sim.sh)는 [기준 커밋 44c6847](https://github.com/HyperNova26/hypernova-robot/tree/44c6847207db06d232d8eee19bccab473123f815)의
`hn_interfaces`를 임시 작업 경로에 추출하고 현재 패키지와 함께 빌드합니다. Git 이력이 없으면 [ZIP 안의 기준 파일을 검사](../../docs/architecture/simulation-guide.md#기준-코드)합니다.
로컬 브랜치를 전환하지 않습니다. 출력 첫 줄의 경로에 빌드 결과와 `build/hn_device_protocol/test_results/`가 남습니다.

### MuJoCo 보행 기록을 포함하는 시험

`python3`에서 MuJoCo 3.12.0, NumPy와 PyYAML을 사용할 수 있어야 합니다. 모델 변환에 필요한 torch가 별도 환경에 있다면
`HN_ACTOR_PYTHON`을 그 환경의 Python 실행 파일로 지정하십시오. 스크립트가 패키지를 설치하지 않습니다.

~~~bash
bash ros_pkgs/hn_device_protocol/test/verify_sim.sh --physics
~~~

1. 같은 커밋의 HYPER v1 URDF, 보행 정책 4999와 합성 평지를 준비합니다.
2. [기록 생성기](./test/physics_trace.py)가 0.5 m/s 전진을 요청하고 50 Hz로 4초를 기록합니다.
   관절 목표가 원본 행동에서 복원되는지, 초기 1초 이후 전진과 관절 움직임이 있는지 검사합니다.
3. [재생 시험](./test/replay.cpp)이 매 스텝 실제 `JointCommand` 메시지를 만들고, 두 보드 구성에서 각각 CMD 4개, FB 4개, STATUS 1개를 처리합니다.
   정책 순서와 다리별 순서를 따로 대조하고, 마지막에 새 명령 없이 만료 시각까지 진행해 출력이 닫히는지 검사합니다.

**2026-12-31 M7 재검증** · 각 축의 명시적 무효와 복구를 포함해 gtest 38개 통과. Cortex-M4용 C 코드 컴파일 통과. 합성 평지에서 초기 1초 이후 평균 전진 속도는 0.497 m/s였습니다.

| 보드 | 스텝 | 축 표본 | 프레임 | 최대 목표각 오차 | 최대 관측각 오차 | 최대 관측 각속도 오차 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| PCBA | 200 | 2,400 | 1,800 | 0.000499644 rad | 0.000499362 rad | 0.000499853 rad/s |
| R7 | 200 | 2,400 | 1,800 | 0.000499644 rad | 0.000499362 rad | 0.000499853 rad/s |

오차는 원본 수치와 바이트 변환 후 복원값의 차이입니다. 두 구성 모두 0.001 단위 양자화의 반 스텝 이내입니다.
두 시험은 같은 로봇의 같은 기록을 각각 재생합니다. 목표각을 적용하기 직전의 관절 위치와 속도를 사용합니다.
정책 제어식에 따라 목표 각속도와 피드포워드 토크는 0입니다. FB의 토크·온도는 재생에서 0으로 채우고 별도 고정 벡터로 단위를 검사합니다.
이 시험으로 실기 제어 성능, CAN 버스 지연, 배터리·모터 센서 정확도나 비상정지 회로의 차단 성능을 판단할 수 없습니다.

## 라이브러리 경계

- [송신 변환](./include/hn_device_protocol/host.hpp)은 [IF-21 JointCommand](https://github.com/HyperNova26/hypernova-robot/blob/44c6847207db06d232d8eee19bccab473123f815/ros_pkgs/hn_interfaces/msg/JointCommand.msg)와 별도의 세션·시각 입력을 받습니다. 원본 승인 시각은 시험 실행기가 제공합니다. ROS 메시지에 없는 허가 세대를 추정하지 않습니다.
- `MODE_ACTIVE`는 이름으로 12축을 찾습니다. 여섯 배열의 길이, 중복·누락, 유한성, 표현 범위, 보드·구성·배율을 검사합니다. 이름 배열이 달라도 같은 축으로 복원합니다. 정수 변환은 가장 가까운 값으로 반올림하며 정확히 절반이면 0에서 먼 쪽을 택합니다.
- 목표가 비어 있는 `MODE_CUT`만 독립적인 STOP으로 바꿉니다. 숫자 2를 모터로 전달하지 않습니다. DAMP, HOLD와 미정의 모드는 거부합니다. 실패한 변환은 이전 출력 묶음도 비웁니다.
- M45의 `encode_handover`는 직전 12축 확인 순번으로 [모의 정지 인계](../../firmware/hn_link/README.md#m45--모의-정지-인계)를 요청합니다. ROS 명령 모드와 기존 STOP은 그대로 유지합니다.
- `can_retry`는 원본 기한·세션과 네 프레임 전체를 다시 검사합니다. 재시도는 원래 바이트를 그대로 사용합니다. 이미 수신기가 관측해 폐기한 순번을 다시 수락하지 않습니다.
- [역방향 변환](./include/hn_device_protocol/telemetry.hpp)은 원본 MCU 시각, 호스트 단조 수신 시각과 순번을 보관합니다. `fresh`는 수신 경과 시간과 같은 세션에서 확인한 MCU 시간 진행을 함께 검사합니다. `complete`는 동일 순번·측정 시각의 12축이 모두 최신이고 정상인지 확인합니다. 한 다리 관측은 개별 조회할 수 있습니다.
- `ingest`의 반환값은 측정값 갱신 여부입니다. 같은 밀리초에 들어온 비상정지·고장과 응답 순번 모순은 별도 `hazards()`에 유지합니다. 이런 상태에서는 `beacon()`을 제공하지 않습니다. 정상 측정만으로 기록을 지울 수 없습니다.
- [M22](../../docs/architecture/firmware-system-acceptance.md)에서는 같은 MCU 밀리초에 더 큰 순번의 FB가 축을 무효화해도 즉시 반영합니다. 이때 `ingest`는 false이며 기존 측정 시각과 값은 유지합니다. `invalid_axis()`와 `complete()`로 유효성을 확인합니다.
- MCU 측에서는 [수신기](../../firmware/hn_link/include/hn_receiver.h)가 전송과 수락·적용을 구분합니다. 양쪽 부팅 ID가 바뀌거나 시계가 역행하면 이전 세션을 사용할 수 없습니다.

## 시험 범위와 다음 단계

| 시험 | 검증 항목 |
| --- | --- |
| [프레임](./test/test_wire.cpp) | 별도 계산한 7종 예제, 데이터 3,584개 단일 비트 반전, 길이·ID·예약 영역·단위·모드 오류 |
| [설정 대조](./test/test_mapping.cpp) 및 [호스트](./test/test_host.cpp) | 두 보드별 12축, 합성 부호·영점·감속비, 정책 순서, 전 모드 값, 잘못된 배열과 범위, 만료와 재전송 |
| [MCU 수신](./test/test_receiver.cpp) | 네 조각의 수신 순서 24가지, 유실·중복·혼합, 일괄 교체, STOP 우선, heartbeat, 재기동과 재사용 차단 |
| [상태 수신](./test/test_telemetry.cpp) | 전원 신호 미확인과 0 구별, 수락·적용 순번, 지연 관측, 같은 시각의 위험 신호, 축별 고장·누락과 IMU |

M2는 표현 범위와 구성 일치 여부를 확인합니다. 송신자가 단위를 잘못 해석하고도 같은 단위 표식과 범위 내 숫자를 보내는 경우는 검출할 수 없습니다.
실기 한계와 센서 신뢰성은 별도로 검증해야 합니다. M3에서 `hn_device`, 가상 MCU, [M1 감시기](../hn_motion_guard/README.md)와 가짜 보행 수신기를 연결해
제어권 경합, 허가 없는 입력, 프로세스 종료와 독립 만료를 시험합니다.
