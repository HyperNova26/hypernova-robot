# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
#
# 위험 하나 (HazardState, SafetyVerdict에서 씀). 번호 목록은 초안이며 팀 합의 전입니다.
# AICV 상태(hn_interfaces/LocomotionStatus, LocalizationStatus)와 대응하는 항목은 이름을 그쪽 상수에 맞췄습니다.
# 대응이 1:1이 아닌 항목은 합치지 않고, 대응하는 상수를 주석에 적습니다.

uint8 TYPE_NONE = 0
uint8 TYPE_ESTOP = 1              # E-stop 눌림
uint8 TYPE_DEVICE_FAULT = 2       # 모터·MCU 고장
uint8 TYPE_MCU_LINK_LOSS = 3      # MCU 통신 단절. 정지합니다
uint8 TYPE_TILTING = 4            # 크게 기울어짐(전도 위험). LocomotionStatus.CODE_TILTING
uint8 TYPE_FALLEN = 5             # 넘어짐. LocomotionStatus.CODE_FALLEN. 그쪽 상태가 풀려도 운영자 재개 전까지 유지
uint8 TYPE_LOCALIZATION_LOST = 6  # 위치 상실·신뢰도 낮음 (R-13). LocalizationStatus.STATUS_LOST, STATUS_DEGRADED(1:1 아님)
uint8 TYPE_STALE_INPUT = 7        # 필수 입력이 오래되거나 끊김. LocomotionStatus.CODE_STALE_INPUT, /locomotion/status 수신 끊김, RobotState의 STALE 값(1:1 아님). LocalizationStatus.STATUS_STALE_INPUT·STATUS_INPUT_TIMEOUT과의 대응은 미정
uint8 TYPE_JOINT_LIMIT = 8        # 관절 목표가 허용 범위 밖
uint8 TYPE_STALLED = 9            # 명령은 있는데 실제로 안 움직임 (R-10)
uint8 TYPE_LOW_BATTERY = 10
uint8 TYPE_APP_LINK_LOSS = 11     # 관제 앱 연결 끊김. Teleop은 정지, Auto는 일시정지 (R-16)

# 심각도. 0~3은 LocomotionStatus.SEVERITY_*(= diagnostic_msgs/DiagnosticStatus level)와 번호·뜻이 같습니다(0만 이름이 다름: OK).
uint8 SEVERITY_INFO = 0       # 알림만. 위험 아님
uint8 SEVERITY_WARN = 1
uint8 SEVERITY_ERROR = 2
uint8 SEVERITY_STALE = 3      # 입력이 끊기거나 오래되어 상태를 모름. 모르면 멈춤
uint8 SEVERITY_CRITICAL = 4   # 가장 심각

uint8 type
uint8 severity
float32 duration_s   # 이 위험이 이어진 시간
string cause         # 추정 원인 (화면 표시용)
