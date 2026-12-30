# Firmware

MCU, 모터 컨트롤러, 센서 인터페이스처럼 보드에 올라가는 저수준 소프트웨어를 둡니다.

## 시뮬레이션 통신 계약

[hn_link](./hn_link/README.md)는 M2에서 Jetson과 STM32가 공유하는 IF-12 프레임과 모의 수신기를 정의합니다.
실기 통신과 플래시 기능은 없으며 [검증 스크립트](../ros_pkgs/hn_device_protocol/test/verify_sim.sh)에서 PC 실행과 Cortex-M4 컴파일을 확인합니다.

## 보드별 기록

target마다 가능하면 이만큼은 남깁니다.

- 지원 보드와 하드웨어 revision
- toolchain과 버전
- build, flash, 복구 절차
- pinout, bus ID, 통신 protocol과 timing
- bench test 결과
- watchdog, safe state, fault code

빌드된 binary와 개인 IDE 설정은 커밋하지 않습니다. release에 binary가 필요하면 source commit, toolchain, checksum, 지원 보드 revision을 같이 배포합니다.
