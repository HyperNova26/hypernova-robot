<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# P2.5 Nucleo 캐리어 조립

2026-12-02 기준입니다. 4층 베어 PCB에 커넥터와 관통홀 부품을 손납땜합니다. J15는 SMT 커넥터입니다. BMI088은 두 암소켓에 직접 꽂고, 두 BOB-10124는 몸통에 고정해 짧은 하네스로 연결합니다. 세 번째와 네 번째 채널도 캐리어 부품을 모두 실장하고, J21·J22의 외부 모듈과 하네스는 확장 시 추가합니다. [Notion EE 요구사항][requirements]

## 기본 실장과 입고 검사

이 조립표의 기준 PCB는 SHA-256 `12293a3209b605174f5c06a1725a684634ced1be4198553ffa43cc83e351876d`입니다. [변경 요약](change-summary.md) · [시제품 시험 및 기록표](bench-test.md)

| 구분 | 작업자가 확인할 수량과 표시 |
| --- | --- |
| 캐리어 1장 | 최종 PCB에 풋프린트 158개가 있습니다. 고정홀 3개, 동박 테스트 포인트 3개, DNP 11개를 제외하면 실장 참조는 141개입니다. J11의 암소켓 2개를 각각 세면 142개 실장품입니다. 앞면에는 J1·J2·J11, 나머지 기본 실장 참조 138개는 뒷면입니다. |
| 캐리어 손납땜 | 관통홀 543점과 뒷면 J15 신호 4점·고정 탭 2점, 합계 549점입니다. 이 수량은 기본 실장 패드 기준이며 별도 모듈·피그테일·크림프·예비품 수량은 구매 BOM에서 확인합니다. |
| 기본 미실장 | J18·R28·R29·C4·D7·D8은 비상정지 상태 입력 옵션입니다. R9–R12는 두 I²C 버스의 추가 풀업 옵션입니다. D6도 미실장입니다. R30–R33 및 R49–R56은 네 채널 모두 실장합니다. |
| 조립 담당 | 캐리어는 베어 PCB로 받습니다. J15는 뒷면 SMT로 작업합니다. J11은 앞면 암소켓 두 개에 셔틀을 직접 꽂습니다. TCAN3413DR/FA249 두 조, J23 EVM 개조품, DIP 변환품, 모듈 헤더는 납품 시 실장 범위와 검사 기록을 대조합니다. 보유 BOB 두 개의 R4 제거와 RTS 풀다운은 모듈별로 검사합니다. |

## 기판과 실장면

최종 외곽은 121 × 99 mm이고, 제작 지정 두께는 1.60 mm, 동박은 외층 35 µm·내층 17.5 µm입니다. 제조 출력과 검증 결과는 [PCB 검증 기록](verification.md)을 따릅니다. 앞면 J1·J2와 J11 두 소켓, 뒷면 커넥터의 잠금턱·케이블 굽힘·지지대 간격을 확인합니다.

CN7·CN10 소켓의 1번 간격은 60.96 mm이고, 각 소켓은 2.54 mm 피치입니다. 실장면에서 ST-LINK가 위를 향할 때 두 소켓 모두 1번은 왼쪽이고 2번은 오른쪽입니다. 3개의 Ø3.2 mm 고정홀을 MB1367 위치에 맞췄으며, 각 홀 중심의 양면 **8 × 8 mm** 구역에 배선·비아·동박 채우기를 제한했습니다. 소켓은 Samtec `SSW-119-03-G-D` 기준입니다. 실제 Nucleo·소켓·지지대를 결합해 핀 삽입 깊이와 부품 간섭을 확인하고, 나사 머리와 와셔의 외곽이 동박 금지 영역 안에 드는지 확인합니다. [ST MB1367 설계 원본][mb1367] · [Samtec SSW 소켓][ssw]

J2-9, J7-2, J10-2, J11-3·13, J21-2, J24-2 등 일부 GND 패드는 동박에 직접 연결되어 손납땜 때 열을 많이 흡수합니다. 소켓을 꽂기 전 이 핀들의 납 젖음과 접지 도통을 확인합니다.

## 캐리어 커넥터

표의 핀은 **캐리어 풋프린트의 1번부터** 나열합니다. 하네스는 기판 실크의 핀 1 표시와 모듈의 신호명을 기준으로 제작합니다. 커넥터를 뒷면에 실장할 때도 핀 번호를 그대로 사용합니다.

| 캐리어 | 커넥터 및 짝 | 핀 1부터 순서 |
| --- | --- | --- |
| J1, J2 | 2.54 mm 2×19 암소켓, Nucleo CN7·CN10 하부 헤더와 결합 | 회로도의 CN7·CN10 핀 번호 |
| J3–J6 | 측면 삽입형 JST XH `S3B-XH-A`, `XHP-3` | RS-485 A, RS-485 B, 신호 GND |
| J7–J10 | 측면 삽입형 JST PH `S5B-PH-K-S`, `PHR-5` | 3.3 V, GND, `TOF_SCL`, `TOF_SDA`, 채널별 XSHUT |
| J11 (P1/P2) | 1.27 mm 관통형 암소켓 1×7과 1×9. 두 열 중심 간격 17.78 mm | J11 패드 1–7은 Bosch P1.1–7, 패드 8–16은 Bosch P2.1–9. 핀별 연결은 아래 표에 기재합니다. |
| J13 | JST PH `B4B-PH-K-S`, `PHR-4` | 3.3 V, GND, `LOCAL_SCL`, `LOCAL_SDA` |
| J14 | JST PH `B6B-PH-K-S`, 2.00 mm 6핀 / `PHR-6` | 1 VIO(Nucleo 3.3 V), 2 GND, 3 CAN_TX, 4 CAN_RX, 5 CAN_STB, 6 VCC(독립 벅 3.3642 V 공칭) |
| J15 | 1.25 mm 측면 삽입형 SMT JST GH `SM04B-GHS-TB`, `GHR-04V-S` 및 `SSHL-002T-P0.2` 단자 | LiDAR `EX_OUT`, `EX_OUT_GND`, 예비 `EX_IN`, 예비 `EX_IN_GND` |
| J16 | JST PH `B2B-PH-K-S`, `PHR-2` | 3.3 V, `BUZZER_SINK` |
| J17 | 상부 삽입형 JST XH `B2B-XH-A`, `XHP-2` | 외부 안정화 5.15–5.25 V, GND |
| J18 | 기본 미실장, 상부 삽입형 JST PH `B3B-PH-K`, `PHR-3` | 비상정지 NC 보조접점, 미연결, GND |
| J19–J22 | 상부 삽입형 JST XH `B7B-XH-A`, `XHP-7` 및 `SXH-001T-P0.6` 단자(22–28 AWG) | 전용 +3V3_RS485, GND, 모듈 RO, 모듈 DI, 모듈 RSE, RS-485 A, RS-485 B |
| J23 | JST XH `B8B-XH-A`, `XHP-8` | 1 PG, 2 EN, 3 보호 VIN, 4 입력 GND, 5 VOUT, 6 출력 GND, 7 VOUT, 8 출력 GND. 8개 캐비티 모두 실장 |
| J24 | 2.54 mm 1×3 암소켓과 #4942 선실장 수직 수헤더 | 보호 VIN, 공통 GND, 승압 6 V VOUT (핀 1과 양끝 라벨을 맞춤) |

PH는 2.00 mm, XH는 2.50 mm, GH는 1.25 mm 피치입니다. ToF, RS-485 모듈, 모터 하네스 양쪽 끝에 채널 번호를 표시합니다. 전선 규격에 맞는 압착 단자나 기성 피그테일을 씁니다. [JST PH 제품 정보][ph] · [JST XH 데이터시트][xh]

J15는 표면실장 커넥터입니다. 기판 뒷면에 GH 4핀의 신호 패드와 금속 고정 탭을 납땜하고, 확대 검사와 하네스 도통 검사를 합니다. 첫 시제품의 GHR-04V-S는 1·2번만 압착하고 3·4번 캐비티를 비웁니다. 라이다 전원은 별도의 DEV-15801 J5(20 V 계약) → 3 A 퓨즈 → JST XA → OEM C1 경로입니다. [R10 배치 및 전압 한계](mechanical/R10_내부_배치안.md) [JST GH 제품 정보][gh]

## J11 BMI088 암소켓 손납땜

캐리어 J11의 P1에는 Sullins `LPPB071NFFN-RC` (7핀), P2에는 `LPPB091NFFN-RC` (9핀)를 각각 1개 사용합니다. 두 소켓은 수직 관통형이며, 완성 도금홀은 Ø0.70 ±0.05 mm입니다. 두 줄 모두 피치는 1.27 mm이고 열 간격은 17.78 mm입니다. [암소켓 홀 도면][imu-socket] · [셔틀 외형·전기 도면][imu]

| 셔틀 핀 | KiCad J11 패드 | 연결 |
| --- | --- | --- |
| P1.1, P1.2 | 1, 2 | Nucleo +3.3 V → VDD, VDDIO |
| P1.3 | 3 | GND |
| P1.4, P1.5 | 4, 5 | 예비, 미연결 |
| P1.6, P1.7 | 6, 7 | 가속도 INT1 → PC2, 자이로 INT3 → PC3 |
| P2.1 | 8 | PA4 → 가속도 CS |
| P2.2 | 9 | PA5 → SCK |
| P2.3 | 10 | PA6 ← SDO (MISO) |
| P2.4 | 11 | PA7 → SDI (MOSI) |
| P2.5 | 12 | PB0 → 자이로 CS |
| P2.6 | 13 | GND → PS, 자이로 SPI 선택 |
| P2.7, P2.8, P2.9 | 14, 15, 16 | 예비 2개와 셔틀 ID 메모리 단자, 미연결 |

모듈을 빼고 두 소켓을 J11의 P1·P2 표시와 맞춰 앞면에 밀착시킵니다. 각 소켓의 양 끝을 먼저 납땜하고 수직과 평행을 확인한 뒤 총 16핀을 마감합니다. 후면 관통 리드, Nucleo 외곽 및 J11 모듈 사이에 간섭이 없는지 실제 조립에서 확인합니다. 최종 배치에서 J11 몸체 중심은 (186.50, 134.00) mm이고, J9·J10의 가장 가까운 패드는 몸체 경계에서 각각 21.15 mm와 5.15 mm 밖에 있습니다. 이 배치에는 종전의 1.5 mm 리드 절단 조건이 없습니다. [배치 대조](layout-verification.json) 인접 패드 절연, P1.1·P1.2 전원, P1.3·P2.6 접지, 독립 CS와 SCK/SDO/SDI 도통을 검사합니다. 양 끝 핀 1을 맞춰 셔틀을 꽂고 센서 축을 로봇 좌표계에 기록합니다.

첫 기판에서 납땜 전에 두 암소켓의 핀이 도금홀에 들어가는지 가조립합니다. 섀시에 고정한 채 셔틀을 수직으로 인출할 공간을 확인합니다.

## Nucleo 솔더 브리지

NUCLEO-G474RE의 MB1367 리비전을 기록합니다. 아래는 P2.5의 실제 헤더 배선에 필요한 연결 상태입니다. 무전원에서 납품 보드의 실장과 도통을 먼저 확인합니다. [ST UM2505 표 4·10–12·16][nucleo] · [캐리어 CN7·CN10 배선표](harnesses.md)

| 기능 | Nucleo 쪽 연결 | 조립 검사 |
| --- | --- | --- |
| 주 전원과 센서 | JP5 5–6(E5V), SB5 ON. 정상 운용 시 JP6 ON | CN7.6이 외부 5 V 입력, U12 → CN7.16이 센서용 3.3 V 출력입니다. |
| BMI088 SPI | SB6 OFF | PA5/SCK(CN10.11)에서 Nucleo 사용자 LED 부하를 분리합니다. |
| 두 번째 다리 TX/RX, 첫 번째 다리 DE | SB33 ON(PC4→CN10.34), SB3 ON(PC5→CN10.6), SB7 ON(PA15→CN7.17) | 각 핀을 해당 헤더까지 도통 검사합니다. Jetson VCP는 ST-LINK의 LPUART1 PA2/PA3 경로(SB17·SB23 ON, SB12·SB20·SB18·SB22 OFF)를 기준으로 합니다. |
| RUN/CAN LED와 다리 신호 분리 | SB35 ON·SB34 OFF로 CN7.36=PC1, SB36 ON·SB37 OFF로 CN7.38=PC0 | CN7.36이 TOF4_XSHUT(PB9/CN10.5)와, CN7.38이 LEG1_DE(PA15/CN7.17)와 각각 직결되지 않았는지 확인합니다. |
| 라이다 SYNC | SB21 OFF | PA0/CN7.28의 입력에 Nucleo 사용자 버튼이 개입하지 않는지 확인합니다. |

## 전원과 조립 순서

캐리어 J17은 부하 상태에서 5.15–5.25 V입니다. F1 뒤 입력은 D9으로 서지를 억제합니다. R75·Q3/Q4·전류 검출 저항 R68로 이어지는 주 경로는 U16이 제어합니다. R68 뒤의 보호 출력에서 두 계통이 분기됩니다. J24의 6 V 승압 후 U6·U14를 거쳐 CN7-6을 공급합니다. R74 0.43 Ω 뒤 J23 조정형 벅이 J19–J22.1과 J14.6을 공급합니다. J14.1의 VIO와 ToF·IMU는 CN7-16의 3.3 V입니다. U15의 출력은 PG·U13이 유효하고 U17도 통신 전압을 허용할 때 켜집니다. [전원 계산 및 실측 조건](power-validation.md)

J19~J22의 1번은 J23 VOUT이며 CN7-16과 독립입니다. 통전 전 두 출력 간 단락 및 공통 GND를 검사합니다. U13·U14·U16·U17은 IC와 기계핀을 공급자가 납땜한 DIP 변환 조립품입니다. U16의 PA0005와 16핀 SOIC IC의 1번 방향을 맞춰 조립한 뒤, DIP 핀 1→16의 순서 **OUT, SENSE, NC, DGATE, SOURCE, HGATE, NC, VCC, SHDN, UV, OV, GND, FLT, ENOUT, TMR, FB**를 핀별 도통 검사합니다. U16.9(SHDN)의 기계핀은 실장하되 캐리어 패드는 미연결이고, U16.10(UV)은 J17_GATE에 연결됩니다. Q3·Q4는 G=1, D=2 및 탭, S=3입니다. 서로 다른 드레인의 금속 탭과 기구 사이를 절연합니다. D16은 K를 보호 출력, A를 GND에 두고 C24는 +를 J24 VIN에 향하게 합니다. 외부 전원으로 먼저 기동한 뒤 데이터 가능한 ST-LINK USB를 연결합니다. [ADI U16 핀·보호 동작](https://www.analog.com/media/en/technical-documentation/data-sheets/ltc4364-1-4364-2.pdf) · [PA0005 치수](https://www.proto-advantage.com/store/datasheets/PA0005.pdf) · [ST Nucleo 설정][nucleo]

D17은 LT1634CCZ-2.5#PBF TO-92 직선 리드입니다. 가운데 핀 2(VOUT/캐소드)는 +3V3_RS485, 바깥 핀 1·3(GND/TEST)은 모두 R63 상단의 로컬 아노드에 연결합니다. 이 접점은 시스템 GND에서 떠 있습니다. R63 1.05 kΩ과 R64 2.49 kΩ이 직렬로 기준소자에 약 0.2 mA를 공급하고, 중간점을 U13 ADJ2로 보냅니다. J23 케이블은 VOUT 두 선과 출력 GND 두 선을 모두 연결합니다. C13과 C26이 J24 승압 출력의 U6 입력을 바이패스하는지 도통 검사합니다. D17 C등급의 보증 주위온도는 0~70 °C입니다. [ADI LT1634 핀맵·전기 사양](https://www.analog.com/media/en/technical-documentation/data-sheets/1634ff.pdf)

DIP 조립품의 상면 1번 표식과 캐리어의 사각 패드를 맞춥니다. U13은 핀 1→8이 ADJ1, ADJ2, REF, GND, /RST, VCC, TMR, SEL입니다. U14는 핀 1→6이 IN, GND, EN, /FAULT, ILIM, OUT입니다. U13의 REF 및 U14의 /FAULT는 캐리어에서 미사용입니다. 조립업체가 어댑터 핀–IC 리드의 도통 기록을 제공하고 첫 캐리어에 납땜하기 전 이 표와 대조합니다. [LTC2909 핀맵](https://www.analog.com/media/en/technical-documentation/data-sheets/2909fb.pdf) · [TPS2553 DBV 핀맵](https://www.ti.com/lit/ds/symlink/tps2553.pdf)

U17은 TLV3501AID를 PA0001과 기계핀에 공급자가 실장한 DIP-8입니다. IC와 어댑터 핀 1→8은 NC, IN−(R77/R78 중점), IN+(D17 아노드), GND, NC, OUT, +3V3_RS485, SHDN(GND)입니다. U15에는 SN74AHC132N을 삽입합니다. U17.6→U15.2, PG/U13→U15.1, U15.3→4·5, U15.6→R67을 도통 검사합니다. C27은 U17 전원 바이패스, C28은 통신 레일에 양극을 둔 220 µF/6.3 V 폴리머입니다. [TI U17](https://www.ti.com/lit/ds/symlink/tlv3501.pdf) · [TI U15](https://www.ti.com/lit/ds/symlink/sn74ahc132.pdf)

## 선택 실장하는 비상정지 보조접점

모터 전원 차단은 외부 비상정지 하드웨어에서 독립적으로 수행합니다. 상태 입력이 필요한 경우 J18과 R28·R29·D7·D8·C4를 함께 실장하고, 외부의 **무전압 NC 보조접점**을 J18의 1번과 3번에 연결합니다. 약 0.3 mA의 저레벨 신호에 적합한 접점을 사용하고, 연결 전에 도통과 외부 전압이 걸려 있지 않은지 확인합니다. 접점이 닫히면 PA11이 저레벨이고, 비상정지로 접점이 열리거나 하네스가 분리되면 고레벨입니다. 펌웨어에서 이 옵션을 사용할 때는 비상정지나 배선 분리를 감지하면 구동 허용을 해제하고, 운용 절차에 따라 재허용을 받아야 합니다. [실물 시험 지침][safety]

## 실장 부품과 완성 모듈

[캐리어 BOM](carrier-bom.csv)은 최종 KiCad 회로도의 부품값·풋프린트·실장 상태를, [구매 BOM](modules-and-mates.csv)은 공급 품번·짝 커넥터와 하네스 부품을 담습니다. [하네스 제작표](harnesses.md)의 길이와 양끝 핀맵을 적용합니다. 완성 모듈의 전원 및 커넥터 방향을 검사한 뒤 캐리어에 꽂습니다.

| 포트·부품 | 시제품 조립 기준 |
| --- | --- |
| J7~J10 | Pololu 3415에 2.54 mm 1×7 수직 수헤더를 **출하 전 실장한 구성**으로 4개 조달합니다. 소매 표준품은 헤더가 동봉됩니다. 구매 발주에 헤더 실장·도통 검사·센서면 방향을 명시하고 견적에서 이 항목을 확인합니다. [Pololu 제품 사양][tof] |
| J11 | Bosch BMI088 Shuttle Board 3.0, `BST00767` 1개. 모듈의 7핀과 9핀 수헤더를 J11의 두 소켓에 직접 체결합니다. [Bosch 도면][imu] |
| J13 | TI 주문품번 `INA228EVM`, SENS063의 INA228AIDGSR 탑재형을 씁니다. SENS063의 공통 기판명으로 237/238 변형을 구별할 수 없어 구매 품번과 DIE_ID의 상위 12비트(0x228)를 확인합니다. 2 mm J3 수헤더의 **짝수 핀**을 쓰고 J1에는 켈빈 센스·VBUS만 배선합니다. [TI EVM 사용자 가이드][ina228] |
| J14·Jetson | TCAN3413DR + FA249 각 1조, 총 2조. SOIC-8과 전원별 100 nF는 공급자 선조립입니다. 칩 3(VCC)→2(GND)와 5(VIO)→2에 각각 100 nF, 양 끝의 7(CANH)–6(CANL)에 120 Ω 1%를 한 개씩 둡니다. 실장 리드에서 FA249 출력 패드까지 도통을 확인합니다. 캐리어 STB는 PB15, Jetson STB는 로컬 GND입니다. [TI 핀도][can] |
| J15 | GH 네 신호 패드와 두 금속 고정 탭을 모두 납땜하고 확대 검사합니다. 1번은 EX_OUT, 2번은 반환선, 3·4번은 예비로 비워 둡니다. |
| J16 | 경고음은 필수입니다. PUI Audio `AT-1740-TT-3-R` 수동 피에조를 하네스에 부착합니다. 4 kHz PWM과 모듈별 패턴을 적용하고 기구 조립 후 시작음·오류음을 확인합니다. 정격 3 Vpp에서 78 dBA/10 cm이며 실물 동작 음량은 측정 대상입니다. 180 Ω 직렬 저항이 3.40 V에서 충전 순간을 약 19 mA로 제한하고 2.2 kΩ이 꺼짐 구간에 방전합니다. D6은 기본 미실장입니다. [PUI 데이터시트][piezo] |
| J19~J22 | SparkFun BOB-10124 보유 2개를 J19·J20에 연결합니다. J21·J22에 같은 모듈 2개를 추가하면 4채널입니다. 몸통 지지대에 고정하고 캐리어의 종단·바이어스는 4채널 모두 실장합니다. [SparkFun v10 회로도][rs485-manual] |
| J23 | 조정형 TPSM365R6FEVM, U1 마킹 TPSM365R6FRDNR. 공급자에게 EVM R11·R9·R16 변경, J5 출력 선택 영구 고정, J3 800 kHz, 입력 TVS·커패시터 선조립 및 출력 시험을 지정합니다. [하네스별 제작 순서](harnesses.md) · [TI 제조사 회로도][buck] |
| J24 | Pololu #4942 U3V16F6, 6 V ±4%를 선정합니다. 동봉 1×3 수직 헤더를 납품 전에 실장하고 13.1×8.1 mm 모듈을 캐리어에 직결합니다. 실크의 VIN·GND·VOUT를 확인하고 역삽을 차단하는 비도전성 가이드로 지지합니다. [Pololu 사양](https://www.pololu.com/product/4942) |

J23은 시제품용 개조 평가보드입니다. 견적에 0201 리워크, 출력 고정, 변형 표시와 검사 기록을 포함합니다. 기구 장착 전에는 전류 제한형 실험 전원과 더미 부하에서 출력 극성, 3.3642 V 공칭, 입력 창 및 PG를 확인합니다.

## 센서 단자 전압과 I²C

센서 전원은 Nucleo U12의 3.3 V입니다. 부하에서 CN7-16 **3.20 V 이상**, CN7과 포트 간 공용 전원·GND 전압 강하 **30 mV 이하**, 접점·리드를 포함한 포트~모듈 왕복 저항 **0.25 Ω 이하**를 시제품 설계/검사 한계로 둡니다. 구리선 26 AWG(20 °C 약 0.134 Ω/m)를 0.20 m 사용한 왕복 저항은 약 54 mΩ, 28 AWG·0.10 m는 약 43 mΩ입니다. 단자·온도·압착 편차를 포함한 실제 루프 저항과 시동 과도응답은 실물 확인 대상입니다.

| 센서 | 모듈 조건 | 계산된 최저 단자 전압 / 하한 여유 |
| --- | --- | --- |
| ToF 3415 | VIN 2.6~5.5 V, 모듈 측정 피크 약 40 mA | 3.20 − 0.030 − 0.040×0.25 = **3.160 V / 0.560 V**. XSHUT을 MCU 오픈드레인으로 구동합니다. [Pololu 사양][tof] |
| BMI088 BST00767 | 모듈 도면의 공급 경로는 P1→JP1/JP2→IC입니다. JP1/JP2 도통 확인, VDD 2.4~3.6 V, VDDIO 1.2~3.6 V. 여유를 둔 10 mA 예산입니다. | CN7-16 ≥3.20 V, 캐리어 공급·리턴·소켓 접점 합계 ≤30 mV 기준 **3.170 V / 0.770 V**. 공급 상한과 SPI/인터럽트 양쪽 유효 레벨도 확인합니다. [Bosch 셔틀 회로][imu] · [BMI088 전기 사양](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf) |

R9/R10과 R11/R12 모두 기본 미실장입니다. 아래는 4개 ToF가 모두 연결된 400 kHz 설계의 상한 배분입니다. C는 각 SCL·SDA **한 선당 총합**입니다. 저항 오차 ±5%, 최고 로직 전압 3.40 V 및 Low 0.4 V를 사용합니다. [NXP I²C 규격][i2c]

| 버스 | 등가 풀업·Low 전류 | 최대 길이 상승 시간 예산 (30~70%) |
| --- | --- | --- |
| I2C2 ToF | 네 모듈의 바깥쪽 10 kΩ 병렬 = 2.50 kΩ. Low에서는 각 FET 반대편의 2.8 V/10 kΩ 네 개까지 포함해 4×[(3.40−0.4)+(2.94−0.4)]/9.50 kΩ = **2.34 mA**. 3 mA 기준 이하입니다. | 각 0.20 m × 4 × 100 pF/m + 보드·커넥터·소자·프로브 50 pF = 130 pF. 외측의 완만한 RC 경계는 0.8473×2.625 kΩ×130 pF = **289 ns**입니다. 레벨시프터 내부 램프/용량도 시험 파형에 포함합니다. [모듈 회로도](https://www.pololu.com/file/0J1188/vl53l0x-and-vl53l1x-time-of-flight-sensor-schematic.pdf) |
| I2C3 INA228 | SENS063 R5/R6 각 4.70 kΩ 하나. Low 전류 ≤(3.40−0.4)/4.465 kΩ = **0.672 mA**. | 0.20 m × 100 pF/m + 보드·커넥터·소자·프로브 40 pF = 60 pF, 0.8473×4.935 kΩ×60 pF = **251 ns**. [TI EVM 회로도][ina228] |

센서가 적으면 I2C2의 등가 저항도 달라집니다. 한 모듈로 시작하는 진단은 100 kHz부터 실행합니다. 400 kHz 허용 기준은 최대 하네스·최대 센서 구성에서 MCU 및 최원단 모두 **tr ≤300 ns**, Low ≤0.4 V와 주소 초기화/ACK 연속 성공입니다. 최장 분기 파형이나 실제 정전용량이 예산을 벗어나면 하네스를 줄이거나 100 kHz를 검증합니다. 빠른 모드에 필요한 경우에는 저항을 임의로 더 실장하기 전에 합산 Low 전류를 다시 계산합니다.

## RS-485 버스 배선

J3–J6의 독립 반이중 버스를 다리별로 하나씩 사용합니다. J19↔J3, J20↔J4, J21↔J5, J22↔J6으로 각 외부 모듈과 모터 버스가 연결됩니다. A/B는 특성 임피던스 120 Ω의 꼬임쌍으로 배선하고, 신호 기준용 GND를 함께 연결합니다. 모듈과 캐리어 사이 A/B도 짧게 짝지어 배선하고, 모터 전원과 리턴은 전용 하네스로 배선합니다. [TI RS-485 설계 지침][rs485-guide]

각 BOB에서 **R4(220 Ω)만 제거**하고 확대 검사합니다. R3은 RTS 표시 LED의 직렬저항으로 실장 상태를 유지합니다. 캐리어 R30–R33은 각 A–B에 120 Ω 1%입니다. 가장 먼 모터에 120 Ω 1% 한 개를 두고, 중간 모터 종단은 해제합니다. 캐리어의 R49/51/53/55는 A→통신 전원 390 Ω, R50/52/54/56은 B→GND 390 Ω입니다. 각 버스의 바이어스는 이 한 곳에서 공급합니다. [SparkFun 회로도][rs485-manual]

버스가 유휴일 때 가장 먼 모터에서 A−B가 +200 mV를 넘고 UART RX가 High인지 확인합니다. 390 Ω과 양단 120 Ω의 공칭 무부하 차동값은 약 +240 mV입니다. 종단·바이어스 공차, 모터 입력 부하와 배선 잡음으로 여유가 줄어듭니다. [트랜시버 데이터시트][rs485-ic]

| 신호 | 각 XHP-7 J19–J22 | BOB-10124 | 모터 포트 J3–J6 |
| --- | --- | --- | --- |
| 통신 VCC | 1 | JP9.1 VCC | — |
| 기준 GND | 2 | JP9.5 GND, JP3.1과 모듈 내부 공통 | 3 |
| 트랜시버 RO → MCU | 3 | JP9.3 TX-O | — |
| MCU → 트랜시버 DI | 4 | JP9.2 RX-I | — |
| 송신 허용 | 5 | JP9.4 RTS. 모듈에서 JP9.5로 10 kΩ | — |
| A | 6 | JP3.2 | 1 |
| B | 7 | JP3.3 | 2 |

JP9.4는 SP3485의 DE와 /RE에 모두 연결됩니다. Low는 수신, High는 송신입니다. JP3.1과 JP9.5는 같은 GND입니다. JP9.5로 기준선을 공급하고 JP3.1은 도통 검사용으로 남겨 모듈까지의 추가 병렬 귀환선을 만들지 않습니다. JP9.4–JP9.5에 10 kΩ을 설치하고, 모듈 쪽을 분리했을 때에도 이 저항이 모듈에 남는지 확인합니다. [SparkFun 원본 보드 도면](https://cdn.sparkfun.com/datasheets/BreakoutBoards/RS485_Breakout_v10.zip)

## 라이다 전원 조립

DEV-15801을 절연 지지대 네 점에 고정합니다. 라이다를 분리하고 20.00 V / 2.50 A 고정 PDO와 5 V 출력 차단을 설정한 뒤 NVM을 다시 읽고 냉간 재기동합니다. J5.1 VSNK에서 XA 보조판 퓨즈(0251003.MXL, 3 A)를 거쳐 XA 1·2로 나누고, J5.2 GND는 XA 3·4로 나눕니다. FUSE IN/OUT과 20 V 극성을 보조판에 표시합니다. J7 VIN에는 부하를 연결하지 않습니다. XA→C1 네 가닥을 각각 도통 확인합니다. 더미부하에서 차단과 원단 전압을 검증한 뒤 ML-X120을 꽂습니다. [구성·인수 기준](mechanical/lidar-power.md)

## 외장 션트와 Jetson SOC 표시

6S 주 팩의 양극에서 메인 퓨즈, 외장 션트, 주 팩 부하 분배부 순으로 연결합니다. R10의 Jetson과 라이다는 별도 Anker A110B의 C1·C2에서 공급합니다. Jetson에 표시하는 INA228 SOC는 6S 주 팩의 잔량입니다. 모터 비상 차단은 분기 이후 외부 모터 전원 하네스에 둡니다. 6S 주 팩의 부하 전류는 외장 션트의 큰 전류 단자와 전원 하네스를 통과합니다.

R10 상부 횡방향 카세트에 RSN-250-50B를 고정합니다. 베이스 중심 (0, 150, 175) mm에서 X 양쪽 66.675 mm 위치의 구멍 두 개를 M4로 고정하고 금속 프레임과 절연합니다. LINE은 −X측, LOAD는 +X측입니다. 배터리·보조 팩을 분리하고 3/8-16 전류 러그, #10-32 켈빈 단자 및 독립 단자 덮개를 조립합니다. INA228EVM 교환 시에는 양 팩·USB 차단과 무전압 확인 후 LOAD 전선을 클립에서 풀어 옆으로 고정하거나 분리합니다. 지주 체결과 하네스·배터리 탈착 검사를 마친 후 통전합니다. [R10 배치·좌표](mechanical/R10_내부_배치안.md)

INA228의 IN+와 IN−는 션트 배터리 측과 부하 측 켈빈 단자에 각각 연결합니다. VBUS는 메인 퓨즈 뒤 션트의 배터리 측에 연결합니다. EVM R1이 미실장인지 확인합니다. 외장 션트 IN+에는 EVM J1.5, IN−에는 J1.3을 사용합니다. J1.6과 J1.4는 비웁니다. VBUS는 J1.2, 기준 GND는 J1.1입니다. **캐리어 J13에는 3.3 V·GND·SCL·SDA만** 연결합니다. 선정품 RSN-250-50B의 0.2 mΩ·±0.1%와 보정값을 적용합니다. 전체 기체의 실제 연속·피크·회생 전류와 부품 온도를 확인합니다. [TI EVM 외장 션트 배선][ina228]

R10 상부 카세트에서는 탭마다 TE 320574의 #10 링에 16 AWG를 압착해 Keystone 3557-2와 1 A ATOF 0287001.L까지 연결합니다. 보호측은 22 AWG로 EVM에 갑니다. 세 소판의 4개 접점 리드·고정홀과 덮개·인출 여유를 실물에 대조합니다. 팩 완충 25.2 V에서 예상 단락전류가 퓨즈의 DC 차단 정격 안에 있는지도 확인합니다.

배터리 전위에 연결되는 가는 IN+·IN−·VBUS 센스선에는 분기점 가까이에 각각의 단락 보호를 둡니다. 보호소자의 DC 정격, 차단 용량과 동작 특성을 최대 팩 전압, 예상 단락전류, 센스선 굵기에 맞춥니다. IN+와 IN−는 켈빈 쌍으로 함께 배선하고 양쪽의 보호소자·입력 필터 임피던스를 맞춥니다. 보호소자를 포함해 무부하 영점, 알려진 전류에서의 측정 오차와 극성, VBUS를 확인한 뒤 캘리브레이션합니다. 센스선 단선이나 측정 이상이 확인되면 전류와 SOC를 무효로 처리합니다. [INA228 입력 필터 지침][ina228-datasheet]

Jetson에서 배터리 SOC와 측정 유효 상태를 표시합니다. 이를 위해 Nucleo에서 J13의 INA228 전압·전류·누적 전하를 읽고 ST-LINK USB 가상 시리얼로 배터리 텔레메트리를 Jetson에 전달하는 소프트웨어 연동이 필요합니다. [TI INA228 데이터시트][ina228-datasheet]

## 첫 통전 순서

1. 무전원으로 J1·J2와 각 모듈의 1번, JP5, 솔더 브리지, 납 젖음, 모듈 헤더 삽입 깊이 및 고정홀을 확인합니다. J15의 금속 탭부터 확인한 뒤 하네스 전수 도통, 전원 간 단락, CAN·RS-485 종단과 바이어스를 확인합니다. BOB별로 R4 제거, R3 실장, 모듈에 남는 10 kΩ을 기록합니다.
2. J24의 VIN/GND/VOUT 방향을 확인해 꽂습니다. Nucleo·USB·센서·모터·J23을 분리한 채, 전류 제한형 시험원을 캐리어 J17에 연결합니다. Nucleo 대신 CN7-6/8에 더미 부하를 걸고 이 헤더에서 직접 전압을 측정합니다. TP1/TP3는 파형 비교용입니다. 정상 기동을 확인한 뒤 출력 제한 및 보호 차단·복귀 시험을 별도로 실시합니다.
3. 개조 J23을 별도 전원·더미 부하에서 먼저 검사합니다. 무전원으로 8핀 하네스를 연결한 뒤 Nucleo 계통 380 mA와 통신 계통 460 mA의 동시 부하를 시험합니다. J4의 두 공통 접속부를 합한 3.26 mΩ 이하, 출력 가지 도체 각각 20 mΩ 이하를 고온에서 켈빈 측정합니다. CN7 전압, U17 재허용, 핫플러그 파형을 [벤치 시험표](bench-test.md)에 기록합니다.
4. 전원을 내린 뒤 Nucleo와 센서, 두 BOB 및 FA249를 연결합니다. JP5 5–6 E5V로 외부 전원을 먼저 인가하고 LD3가 켜진 뒤 ST-LINK USB를 연결합니다. USB·단일 레일 역급전 검사는 통제된 별도 시험으로 진행합니다. 온도별 CN7-6/8, 원격 SP3485 핀 8–5 및 각 버스 해제 시점을 확인합니다. [ST UM2505 §7.4.1][nucleo]
5. 네 ToF의 XSHUT을 순차 해제해 주소를 할당합니다. J11의 두 CS와 인터럽트, J13 INA228, J14 CAN-FD, J15 SYNC, J16 경고음과 Jetson의 SOC 유효 표시를 확인합니다. J18 옵션 실장 여부 및 외부 비상정지 경로를 기록합니다. 한 다리 저부하 PoC와 보유 BOB 2개의 통신 결과, 향후 4개 동시 시험 결과는 각각 기록합니다. [벤치 시험표](bench-test.md) · [실물 시험 지침][safety]

[requirements]: https://app.notion.com/p/42345bd871788017a5bbf7cbe5e0e705
[ph]: https://www.jst.com/products/crimp-style-connectors-wire-to-board-type/ph-connector/
[xh]: https://www.jst.com/wp-content/uploads/2025/06/eXH.pdf
[gh]: https://www.jst-mfg.com/product/index.php?lang=2&series=105
[rs485-manual]: https://cdn.sparkfun.com/datasheets/BreakoutBoards/RS485_Breakout_v10.pdf

[rs485-ic]: https://www.maxlinear.com/ds/sp3481_3485.pdf
[rs485-guide]: https://www.ti.com/lit/an/slla272d/slla272d.pdf
[tof]: https://www.pololu.com/product/3415
[imu-socket]: https://www.sullinscorp.com/drawings/72_LPPB___1NFFN-RC%2C_10955.pdf
[imu]: https://www.bosch-sensortec.com/media/boschsensortec/downloads/shuttle_board_flyer/application_board_3_1/bst-bmi088-sf000.pdf
[piezo]: https://api.puiaudio.com/filename/AT-1740-TT-3-R.pdf
[ina228]: https://www.ti.com/lit/ug/sbou241e/sbou241e.pdf
[ina228-datasheet]: https://www.ti.com/lit/ds/symlink/ina228.pdf
[can]: https://www.ti.com/lit/ds/symlink/tcan3413.pdf
[buck]: https://www.ti.com/lit/ug/snvu834/snvu834.pdf
[nucleo]: https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf
[mb1367]: https://www.st.com/resource/en/board_manufacturing_specification/mb1367_bdp.zip
[ssw]: https://www.samtec.com/products/ssw-119-03-g-d
[i2c]: https://www.nxp.com/docs/en/user-guide/UM10204.pdf
[safety]: ../../../docs/operations/safety.md
