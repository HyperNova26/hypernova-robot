<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# 캐리어 커넥터와 하네스 제작표

2026-12-04 · socket 구성 · 번호는 캐리어 패드 기준입니다. 하우징 결합면과 전선 삽입면은 좌우가 바뀝니다. 각 끝에 장치명과 핀 1을 표시한 뒤 사각 패드부터 상대 장치의 실제 리드까지 검사합니다. NC 캐비티에는 단자를 넣지 않습니다.

## 자재와 길이

보드 부품과 핀은 [캐리어 넷리스트](../kicad/netlist.json) 기준입니다. 선경과 길이는 [기존 하네스 제작치](../../nucleo-shield-p25/harnesses.md)를 참고한 시제품 편도 제작 상한입니다. J2·J24·J25의 500 mm는 새 경로의 가조립 제안이며 실물 경로와 입력 레벨 확인 후 확정합니다. 직결 행은 짝 하우징 대신 실물 모듈의 수헤더를 표시합니다.

| 위치 | 보드 시리즈·규격 및 MPN | 짝 하우징·헤더 | 캐리어 측 압착 단자 | AWG | 최대 길이·목표 |
| --- | --- | --- | --- | --- | --- |
| J1 | JST XH 1x2 · B2B-XH-A(LF)(SN) | XHP-2 | SXH-001T-P0.6 | 22 | 300 mm |
| J2 | JST PH 1x2 · B2B-PH-K-S(LF)(SN) | PHR-2 | SPH-002T-P0.5S | 26 | 500 mm 제안 |
| J3 | 2.54 mm 1x05 + 1x03 · SSW-105-01-G-S + SSW-103-01-G-S | BOB JP9·JP3 수헤더 | 직결 | 해당 없음 | 0 mm |
| J4 | 2.54 mm 1x05 + 1x03 · SSW-105-01-G-S + SSW-103-01-G-S | BOB JP9·JP3 수헤더 | 직결 | 해당 없음 | 0 mm |
| J5 | 2.54 mm 1x05 + 1x03 · SSW-105-01-G-S + SSW-103-01-G-S | BOB JP9·JP3 수헤더 | 직결 | 해당 없음 | 0 mm |
| J6 | 2.54 mm 1x05 + 1x03 · SSW-105-01-G-S + SSW-103-01-G-S | BOB JP9·JP3 수헤더 | 직결 | 해당 없음 | 0 mm |
| J7 | JST XH 1x3 · B3B-XH-A(LF)(SN) | XHP-3 | SXH-001T-P0.6 | 24 | 1 m/다리 |
| J8 | JST XH 1x3 · B3B-XH-A(LF)(SN) | XHP-3 | SXH-001T-P0.6 | 24 | 1 m/다리 |
| J9 | JST XH 1x3 · B3B-XH-A(LF)(SN) | XHP-3 | SXH-001T-P0.6 | 24 | 1 m/다리 |
| J10 | JST XH 1x3 · B3B-XH-A(LF)(SN) | XHP-3 | SXH-001T-P0.6 | 24 | 1 m/다리 |
| J11 | 2.54 mm 2x19 · SSW-119-03-G-D | MB1367 CN7 | 직결 | 해당 없음 | 0 mm |
| J12 | 2.54 mm 2x19 · SSW-119-03-G-D | MB1367 CN10 | 직결 | 해당 없음 | 0 mm |
| J13 | 2.54 mm 1x04 · SSW-104-01-G-S | FA249 1×4 수헤더 | 직결 | 해당 없음 | 0 mm |
| J14 | 2.54 mm 1x04 · SSW-104-01-G-S | FA249 1×4 수헤더 | 직결 | 해당 없음 | 0 mm |
| J15 | JST XH 1x3 · B3B-XH-A(LF)(SN) | XHP-3 | SXH-001T-P0.6 | 24 | 500 mm |
| J16 | 1.27 mm 1x07 + 1x09 · LPPB071NFFN-RC + LPPB091NFFN-RC | BST00767 P1·P2 | 직결 | 해당 없음 | 0 mm |
| J17 | JST PH 1x5 · B5B-PH-K-S(LF)(SN) | PHR-5 | SPH-002T-P0.5S | 26 | 200 mm |
| J18 | JST PH 1x5 · B5B-PH-K-S(LF)(SN) | PHR-5 | SPH-002T-P0.5S | 26 | 200 mm |
| J19 | JST PH 1x5 · B5B-PH-K-S(LF)(SN) | PHR-5 | SPH-002T-P0.5S | 26 | 200 mm |
| J20 | JST PH 1x5 · B5B-PH-K-S(LF)(SN) | PHR-5 | SPH-002T-P0.5S | 26 | 200 mm |
| J21 | JST PH 1x4 · B4B-PH-K-S(LF)(SN) | PHR-4 | SPH-002T-P0.5S | 26 | 200 mm |
| J22 | JST GH 1x04 side entry · SM04B-GHS-TB(LF)(SN) | GHR-04V-S | SSHL-002T-P0.2 | 28 | 150 mm + OEM ≤3.12 m |
| J23 | JST PH 1x2 · B2B-PH-K-S(LF)(SN) | PHR-2 | SPH-002T-P0.5S | 26 | 150 mm 목표 |
| J24 | JST XH 1x5 · B5B-XH-A(LF)(SN) | XHP-5 | SXH-001T-P0.6 | 26 | 500 mm 제안 |
| J25 | JST PH 1x2 · B2B-PH-K-S(LF)(SN) | PHR-2 | SPH-002T-P0.5S | 26 | 500 mm 제안 |

## 캐리어 핀 번호별 신호

| 위치 | 패드 번호와 넷 이름 |
| --- | --- |
| J1 | 1 VIN12_RAW · 2 GND |
| J2 | 1 RUN_SEND · 2 EXT_INTLK_RET |
| J3 | 1 COMM_3V3 · 2 DI1 · 3 RO1 · 4 DE1 · 5 GND · 6 GND · 7 RS485_A1 · 8 RS485_B1 |
| J4 | 1 COMM_3V3 · 2 DI2 · 3 RO2 · 4 DE2 · 5 GND · 6 GND · 7 RS485_A2 · 8 RS485_B2 |
| J5 | 1 COMM_3V3 · 2 DI3 · 3 RO3 · 4 DE3 · 5 GND · 6 GND · 7 RS485_A3 · 8 RS485_B3 |
| J6 | 1 COMM_3V3 · 2 DI4 · 3 RO4 · 4 DE4 · 5 GND · 6 GND · 7 RS485_A4 · 8 RS485_B4 |
| J7 | 1 RS485_A1 · 2 RS485_B1 · 3 GND |
| J8 | 1 RS485_A2 · 2 RS485_B2 · 3 GND |
| J9 | 1 RS485_A3 · 2 RS485_B3 · 3 GND |
| J10 | 1 RS485_A4 · 2 RS485_B4 · 3 GND |
| J13 | 1 CAN_TX · 2 GND · 3 COMM_3V3 · 4 CAN_RX |
| J14 | 1 MCU_3V3 · 2 CANL · 3 CANH · 4 CAN_STB |
| J15 | 1 CANH · 2 CANL · 3 GND |
| J16 | 1 MCU_3V3 · 2 MCU_3V3 · 3 GND · 4 NC · 5 NC · 6 IMU_INT1_ACC · 7 IMU_INT3_GYR · 8 IMU_CS_ACC · 9 IMU_SCK · 10 IMU_MISO · 11 IMU_MOSI · 12 IMU_CS_GYR · 13 GND · 14 NC · 15 NC · 16 NC |
| J17 | 1 MCU_3V3 · 2 GND · 3 TOF_SCL · 4 TOF_SDA · 5 TOF_XSHUT1 |
| J18 | 1 MCU_3V3 · 2 GND · 3 TOF_SCL · 4 TOF_SDA · 5 TOF_XSHUT2 |
| J19 | 1 MCU_3V3 · 2 GND · 3 TOF_SCL · 4 TOF_SDA · 5 TOF_XSHUT3 |
| J20 | 1 MCU_3V3 · 2 GND · 3 TOF_SCL · 4 TOF_SDA · 5 TOF_XSHUT4 |
| J21 | 1 MCU_3V3 · 2 GND · 3 INA_SCL · 4 INA_SDA |
| J22 | 1 SYNC_IN · 2 GND · 3 NC · 4 NC · MP GND |
| J23 | 1 MCU_3V3 · 2 BUZZ_SW |
| J24 | 1 MCU_3V3_PROT · 2 GND · 3 DOCK_PRESENT_EXT · 4 CHG_ACTIVE_EXT · 5 CHG_HEALTHY_EXT |
| J25 | 1 MCU_3V3_PROT · 2 ESTOP_EXT |

J22의 MP는 GND에 연결된 고정 탭 두 곳입니다. J16은 P1.1–7이 패드 1–7, P2.1–9가 패드 8–16이며 패드 13은 PS=GND입니다.

### Morpho J11(CN7)·J12(CN10)

각 칸은 Nucleo 핀 이름 / 캐리어 넷입니다. NC는 이 캐리어에서 배선하지 않은 핀입니다.

| 홀수 | J11 CN7 | J12 CN10 | 짝수 | J11 CN7 | J12 CN10 |
| --- | --- | --- | --- | --- | --- |
| 1 | PC10 / MCU_TX1 | PC9 / INA_SDA | 2 | PC11 / MCU_RX1 | PC8 / INA_SCL |
| 3 | PC12 / MCU_TX4 | PB8 / NC | 4 | PD2 / MCU_RX4 | PC6 / TOF_XSHUT1 |
| 5 | VDD / NC | PB9 / TOF_XSHUT4 | 6 | E5V / E5V | PC5 / MCU_RX2 |
| 7 | BOOT0 / NC | VREFP / NC | 8 | GND / GND | USB5V / NC |
| 9 | NC / NC | GND / GND | 10 | NC / NC | NC / NC |
| 11 | NC / NC | PA5 / IMU_SCK | 12 | IOREF / NC | PA12 / MCU_DE2 |
| 13 | PA13 / NC | PA6 / IMU_MISO | 14 | NRST / NRST | PA11 / ESTOP_SENSE |
| 15 | PA14 / NC | PA7 / IMU_MOSI | 16 | 3V3 / MCU_3V3 | PB12 / CAN_RX |
| 17 | PA15 / MCU_DE1 | PB6 / CHG_HEALTHY | 18 | 5V / NC | PB11 / MCU_RX3 |
| 19 | GND / GND | PC7 / TOF_XSHUT2 | 20 | GND / GND | GND / GND |
| 21 | PB7 / TOF_XSHUT3 | PA9 / TOF_SCL | 22 | GND / GND | PB2 / MCU_TX_EN |
| 23 | PC13 / NC | PA8 / TOF_SDA | 24 | VIN / NC | PB1 / BUZZER_PWM |
| 25 | PC14 / NC | PB10 / MCU_TX3 | 26 | NC / NC | PB15 / CAN_STB |
| 27 | PC15 / NC | PB4 / MCU_DE4 | 28 | PA0 / LIDAR_SYNC_MCU | PB14 / MCU_DE3 |
| 29 | PF0 / NC | PB5 / CHG_ACTIVE | 30 | PA1 / DOCK_PRESENT | PB13 / CAN_TX |
| 31 | PF1 / NC | PB3 / NC | 32 | PA4 / IMU_CS_ACC | AGND / GND |
| 33 | VBAT / NC | PA10 / LED_FAULT | 34 | PB0 / IMU_CS_GYR | PC4 / MCU_TX2 |
| 35 | PC2 / IMU_INT1_ACC | PA2_PC4 / NC | 36 | PC1 / LED_RUN | NC / NC |
| 37 | PC3 / IMU_INT3_GYR | PA3_PC5 / NC | 38 | PC0 / LED_CAN | NC / NC |

## 상대편 결선과 검사

- **전원·허가 접점** — J1.1은 보호 분기의 12 V, J1.2는 귀환입니다. J2.1–2에는 RUN에서만 닫히는 무전압 접점을 사용합니다. J2·J23·J25는 같은 PH 2핀이므로 키만으로 식별할 수 없습니다. 양끝에 기능명을 붙입니다. J24는 도킹 상태, J25는 비상정지 보조접점입니다. J24.1/J25.1의 보호된 3.3 V를 사용하고 도크 24 V를 연결하지 않습니다.
- **다리 1–4** — J7–J10의 1/2/3은 **A/B/GND**이며 BOB JP3의 1/2/3은 **GND/A/B**입니다. 따라서 다리 1→JP3.2, 2→JP3.3, 3→JP3.1을 확인합니다. J3–J6에서는 패드 1–5가 JP9.1–5이고 6–8이 JP3.1–3입니다. A/B는 120 Ω 특성 임피던스 꼬임쌍으로 마지막 모터까지 이어 가며, 굵은 모터 전원 귀환은 별도 분배합니다.
- **CAN** — J13/J14에 어댑터를 직결합니다. 180° 회전한 J14의 1번은 SOIC 핀 5입니다. J15.1/2/3은 Jetson 측 TCAN 핀 7/6/2로 갑니다. H/L에 120 Ω 특성 임피던스 꼬임쌍을 사용합니다. J7–J10과 J15는 동일 XH 3핀이므로 포트를 구분해 표시합니다.
- **ToF** — J17–J20의 1/2/3/4/5를 #3415의 VIN/GND/SCL/SDA/XSHUT(모듈 패드 2/3/5/4/6)에 연결합니다. 모듈의 VDD·GPIO1은 비웁니다. PH 5핀 선압착 피그테일 또는 PHR-5↔M20-1060700 완성 케이블을 사용합니다. 후자를 직접 만들 때 모듈 측 단자는 M20-1180042입니다.
- **INA** — J21.1/2/3/4를 SENS063 J3.6/.4/.10/.12에 연결합니다. PH 4핀 피그테일 또는 PHR-4↔M22-3020600(짝 단자 M22-3050042) 완성선을 사용합니다. SCB/PAMB·USB는 분리합니다. 션트 전력·켈빈 배선은 별도입니다.
- **LiDAR** — J22.1/2를 OEM SIG_OUT/SIG_OUT_GND(원형 C1.7/.8)에 연결합니다. 캐리어 내부 `R43(1.5 kΩ)`이 `MCU_3V3 → SYNC_IN` 오픈컬렉터 풀업(약 2.07 mA @ 3.3 V, active-low `TIM2_CH1` 하강 에지)을 제공합니다. **GH 3·4는 NC**입니다. GH 28 AWG 선압착 리드 두 개만 넣고 OEM SIG_IN·SIG_IN_GND의 끝을 **한 가닥씩** 절연합니다. OEM 색상보다 핀 번호·신호 라벨을 우선합니다.
- **부저** — J23.1은 피에조 +, J23.2는 Q3가 스위칭하는 −입니다. 실장 경로를 따라 ≤150 mm를 목표로 재고 장력을 완화합니다.
- **압착 절감** — BOB socket 직결로 flying의 캐리어 측 7접점 × 4채널 = **−28개 압착**입니다(1ch −7, 2ch −14). 다리 버스 단자는 그대로 필요합니다. flying의 7핀 순서는 1 VCC, 2 GND, 3 RO, 4 DI, 5 DE, 6 A, 7 B입니다. 위 socket 8패드 표와 구분합니다.

무전원에서 전 심의 양단 도통·인접 심 절연을 확인하고 단자를 가볍게 당겨 래치 체결을 검사합니다. 완성선도 같은 검사를 거칩니다. 하네스 ID ______ · 실제 길이 ______ mm · 핀 검사 ______ · 작업자 ______. [전원 인가 전 검사](bench-test.md)
