<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite · Rev L3

2026-12-13 · Windows · KiCad 10.0.6 · 127 × 105 × 1.60 mm · 4층 · JLC04161H-7628

**CAD 및 제작 파일 검사를 통과했습니다.** [Stage 3 검사서](kicad/fab/pcba-stage3/pcba_stage3_audit.md)의 ZIP, BOM, CPL은 좌하단 원점을 쓰는 한 세트입니다. [기판 제조 자료](kicad/fab/README.md)에 별도 ZIP, [1:1 인쇄물](kicad/fab/check-1to1-print.pdf)과 [상면](kicad/fab/render-top.png)·[하면](kicad/fab/render-bottom.png)·[사시도](kicad/fab/render-iso.png)가 있습니다. 발주 전 EasyEDA 부품 방향 대조가 남았습니다. 실물 조립과 전원·차단 시간 시험은 진행하지 않았습니다.

## 설계 및 실장

- U4–U7에 SP3485EN을 내장한 RS-485 4채널입니다. 각 채널에 SM712 ESD 보호와 120 Ω 0.25 W SMD 종단을 배치했습니다. R39는 CAN 종단입니다. SPI에는 33 Ω 직렬 댐핑 저항을, D4–D6에는 0805 SMD LED를 사용합니다.
- J1은 12 V용 XH-2P입니다. **RUN ONLY XH-3P**로 표시한 J2는 SMW250-03입니다. 무전압 접점은 1번 RUN_SEND와 3번 EXT_INTLK_RET 사이에만 연결하고 2번 NC는 비웁니다. R1(470 Ω), R2(2.2 kΩ), R68(1 kΩ)과 D7(BZT52C4V7, C2116)을 J2 옆에 모았습니다. 접점을 닫으면 5 V에서 공칭 2.970 V입니다.
- SMW250용 PTH 25개와 Morpho용 76개는 Ø1.05 mm입니다. PS1·PS2 소켓용 PTH 6개는 Ø0.90 mm입니다. H1–H4는 Ø3.20 mm NPTH이며 4층 모두 공칭 Ø8.0 mm 영역에서 동박을 제외합니다.
- [4채널 BOM](kicad/bom-4ch.csv)은 기판 실장 부품 142개와 납땜점 473개입니다. Top SMD 121개, Bottom SMD 0개, 상면 페이스트 개구 324개입니다. LCSC 코드는 **30종**입니다. Q2·Q3는 Q1과 같은 C20917이고 R72–R74는 기존 C17414입니다. R34만 C17556에서 [C17709](https://jlcpcb.com/partdetail/18397-0805W8F4703T5E/C17709)로 교체했습니다.
- 비용 산정 기준은 Basic 18종, Preferred Extended 4종(추가 피더비 $0), Paid Extended 8종입니다. [공개 목록](scripts/catalog_classes.json)에서 Basic 18종과 Preferred 4종을 확인했습니다. 나머지는 Extended 6종과 등급 미확인 2종입니다. 실시간 유료 등급과 재고는 발주 견적으로 확인합니다. 남은구매BOM 원본은 보존했으며 L3 조립 시 최신 4채널 BOM을 대조합니다.

## 기구 및 배선 검증

[검사 결과](kicad/fab/verification.json)의 단위는 mm입니다. 배선 길이는 비아 배럴과 부품 내부를 제외한 동박 중심선 길이입니다.

| 항목 | 결과 | 측정 기준 |
| --- | ---: | --- |
| 외곽 | 127.0 × 105.0 | Edge.Cuts, 모서리 R3 |
| J2.3 → D7.1 캐소드 | 4.100 | F.Cu 직선, 비아 0개 |
| H2 ↔ J7 | 2.250 | Ø8 와셔와 2번 핀 중심의 11 × 11 결합 외형 가정 |
| H3 ↔ J15 / J23 | 2.183 / 2.000 | Ø8 와셔에서 F.Fab 본체까지, courtyard까지 1.574 / 1.525 |
| J16 ↔ J19 | 3.090 | 수직 BMI088 26 × 5 및 동쪽 스위치 2 포함, J19 F.Fab 기준 |
| PS1 ↔ Nucleo | 2.666 | Murata OKI-78SR 수직형 깊이 8.636, PS1 위치 유지 |
| H1 / H2 / H3 / H4 동박 제외 지름 | 7.999999 / 7.999999 / 8.000000 / 7.999998 | 두 ZIP의 4층 Gerber 채움 경계와 PCB 배선·패드 검사 |
| IMU_SCK / MOSI / MISO | 31.169469 / 20.909882 / 11.093176 | R69 / R70 / R71 양측 합계, 비아 1 / 1 / 0개 |

RS-485·CAN과 J23, J19·J20을 동쪽으로 2 mm 옮겼습니다. H2를 안쪽에 두고 R9를 R35 위로 옮겼습니다. J7–J10은 20 mm 피치로 조정하고 J15를 북쪽으로 1 mm 옮겨 RS-485 하우징 사이와 CAN까지 각각 10 mm 이상을 확보했습니다. 결합 플러그, 래치, 나사 머리, 스위치의 실제 치수와 제조 공차는 조립 전에 확인합니다.

## NRST 및 송신 허가

J11.14와 TP9의 NRST는 R34(470 kΩ)로 풀다운하고 R74(10 kΩ)를 거쳐 Q2 게이트로 전달합니다. Q2 드레인 NRST_INV_n은 Q3 게이트로, Q3 드레인 NRST_BUF는 U1.13으로 연결합니다. 두 AO3400A의 소스는 GND이며 R72·R73은 각각 COMM_3V3에 연결한 10 kΩ 풀업입니다. Q1–Q3의 PCB 패드 순서는 G/S/D이며 CPL은 모두 Top 180°입니다.

| 3.3 V 정상상태 가정 | Q2 게이트 | NRST_INV_n | U1.13 | PB2와 RUN이 HIGH일 때 U2 |
| --- | ---: | ---: | ---: | --- |
| 정상, 풀업 25–55 kΩ | 2.954–3.133 V | 0 V | 3.3 V | 활성 |
| 리셋 유지 | 0 V | 3.3 V | 0 V | Hi-Z |
| J11.14 단선 후 방전, 누설 +100 nA | 0.048 V | 3.3 V | 0 V | Hi-Z |

표는 공칭 부품과 이상적인 스위치로 계산했습니다. ±100 nA에서 TP9는 ±47 mV이고 R74까지 포함한 게이트는 ±48 mV입니다. [AO3400A 데이터시트](https://www.aosmd.com/sites/default/files/res/datasheets/AO3400A.pdf#page=2)의 최소 문턱 0.65 V는 드레인 전류 250 µA 기준입니다. 누설 시험 조건과 실제 바이어스·온도는 다를 수 있습니다. 느린 NRST 신호와 U1.13을 분리했지만 잔류 전하와 R73 및 부하 용량이 전환 시간에 영향을 줍니다. 단선 직후의 차단 지연과 [U1](https://www.ti.com/lit/ds/symlink/sn74lvc10a.pdf#page=4)의 입력 파형은 실측해야 합니다.

## 조립 및 통전 전 확인

1. 모터 전원을 격리하고 독립 차단을 유지합니다. 단락, PS1 5 V와 PS2 3.3 V 방향(VIN, GND, OUT), [JP5의 E5V 설정](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=19)을 확인합니다. USB를 분리한 뒤 전류를 제한하여 12 V를 인가합니다. 기동·저전압·전원 상실 시의 동작과 부하 시 CN7.6의 4.75 V 및 가장 먼 채널의 3.135 V 하한을 확인합니다.
2. 전원을 끈 상태에서 J16의 2.54 mm 1×9 소켓에 BMI088V1.0을 SPI로 설정해 장착합니다. 서쪽 사각 패드부터 VCC, GND, MISO(PA6), MOSI(PA7), SCLK(PA5), CSB1(PA4), CSB2(PB0), INT1(PC2), INT3(PC3) 순입니다. PA5 사용 전 [SB6](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=23)을 개방합니다.
3. PB2 사용 전에 SWD 전용으로 설정하고 PB2 및 DE 출력을 LOW로 초기화합니다. 도크 입력을 읽기 전 PWR 클록과 `PWR_CR3.UCPD1_DBDIS`를 설정합니다. TP7(RUN), TP8(PB2), TP9(NRST), U1.13, TP6(HIGH에서 송신 차단)와 각 DE를 함께 측정합니다. 리셋, J11.14 단선, RUN 개방, 전원 순서에 따른 오송신 여부와 버스 해제 시간을 확인합니다. 이상 시 독립 차단을 유지하고 전원을 분리합니다. 변경 전 설계로 복귀할 때는 해당 리비전의 기판과 하네스를 한 세트로 사용합니다.

## 재생성 및 검사

이 디렉터리에서 KiCad 10.0.6 내장 Python으로 다음 순서대로 실행합니다.

```powershell
$py = 'C:\Program Files\KiCad\10.0\bin\python.exe'
& $py -B scripts/build_schematic.py
& $py -B scripts/build_pcb.py
& $py -B scripts/build_fab.py
& $py -B scripts/check_a02_clearance.py kicad/nucleo-carrier-lite.kicad_pcb --all-0402
```

[ERC](kicad/erc.json)의 오류·경고와 [DRC](kicad/drc.json)의 오류·경고·미연결·회로도 불일치는 모두 0건입니다. 157개 풋프린트에서 0402는 0개입니다. [제조 파일 해시](kicad/fab/SHA256SUMS.txt) 11/11개와 [Stage 3 해시](kicad/fab/pcba-stage3/SHA256SUMS.txt) 5/5개가 일치합니다. PCB와 CPL 내부의 극성·방향 검사는 32/32개입니다. 외부 대조 자료가 없어 EasyEDA 검사는 0/32개입니다. 네트워크가 가능한 환경에서 같은 Python으로 `scripts/verify_catalog.py --refresh`를 실행하고 제작 파일을 다시 생성하면 공급사 대조 결과가 반영됩니다.
