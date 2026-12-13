<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite · Rev L3 · Stage 3

2026-12-13 · KiCad 10.0.6 · 127 × 105 × 1.60 mm · 4층 · JLC04161H-7628 · 녹색 솔더 마스크

이 폴더의 Gerber·드릴 ZIP, BOM 및 CPL을 한 세트로 사용합니다. Gerber와 CPL의 원점은 좌하단입니다.
조립 및 전원 인가 전에 [안전 조건과 검증 한계](../../../STATUS.md)를 확인합니다.

## JLCONE 실장

| 항목 | 검사 결과 |
| --- | --- |
| Top / Bottom SMD | 121 / 0개 |
| Top / Bottom 페이스트 개구 | 324 / 0개 |
| 고유 LCSC 코드 | 30개 |
| 설계 기준 Basic / Preferred Extended($0) / Paid Extended | 18 / 4 / 8 |
| 공급사 대조 Basic / Preferred Extended / Paid Extended | unverified / unverified / unverified |
| BOM / CPL 인코딩 | UTF-8, BOM 없음 |
| PCB 핀 연결 및 CPL 기준 방향 대조 | 32 / 32개, 32 / 32개 |
| EasyEDA 방향 대조 | 0 / 32개 |
| Q1·Q2·Q3 (AO3400A, C20917) | Top, SOT-23, 모두 180° |
| J22 서쪽 케이블 입구 | X 6.0000 mm, Y 18.5000 mm, 270° |

**발주 보류** · 실장 전에 미확인 부품의 EasyEDA 원점, 핀 번호와 회전각을 확인해야 합니다.
U1–U7, Q1–Q3, D1–D20, D_REV1 및 J22를 대상으로 합니다.
D4·D5는 녹색, D6은 적색이며 1번 패드가 캐소드입니다. D17–D20은 A, B, GND 순입니다.
KiCad 기준각에 SOIC는 +270°, SOT-23은 +180°를 적용했습니다. J22는 중심을 동쪽으로 0.25 mm 옮겼습니다.
나머지는 KiCad 각도를 유지했습니다. 외부 라이브러리 대조와 PCB 내부 검사는 별도로 집계합니다.

[공개 목록](../../../scripts/catalog_classes.json)에서 Basic 18종과 Preferred 4종을 확인했습니다.
Extended 표기만 확인한 6종과 등급 미확인 2종은 유료 여부를 확정할 수 없습니다.
재고와 실장 비용은 주문 시점 견적에서 확인합니다. [검사 상세](../verification.json)에서 실제 대조 범위를 확인합니다.
Q2·Q3와 R72–R74는 기존 코드를 사용합니다. R34는 C17556에서 C17709로 교체하여 코드 수는 같습니다.

## NRST 2단 비반전 버퍼

J11.14와 TP9의 NRST에 R34(470 kΩ)를 GND로 연결하고 R74(10 kΩ)를 통해 Q2 게이트를 구동합니다.
Q2 드레인은 Q3 게이트에, Q3 드레인은 U1.13에 연결했습니다. 두 소스는 GND입니다.
R72와 R73은 각각 드레인을 COMM_3V3로 당기는 10 kΩ 저항입니다. PCB에서 네 신호의 전체 패드 목록을 검사했습니다.

| 조건 | Q2 게이트 | NRST_INV_n | NRST_BUF (U1.13) | PB2와 RUN이 HIGH일 때 U2 |
| --- | ---: | ---: | ---: | --- |
| 정상, 55 kΩ 풀업 | 2.954 V | 0 V | 3.3 V | 활성 |
| 리셋 유지 | 0 V | 3.3 V | 0 V | Hi-Z |
| J11.14 단선 후 방전, +100 nA | 0.048 V | 3.3 V | 0 V | Hi-Z |

3.3 V, 공칭 저항, 이상적인 스위치의 정상상태 계산입니다. 풀업 25–55 kΩ에서 정상 게이트 전압은
2.954–3.133 V입니다. 단선 시 ±100 nA만 가정하면 TP9는 ±47 mV, R74를 포함한 게이트는 ±48 mV입니다.
[AO3400A](https://www.aosmd.com/sites/default/files/res/datasheets/AO3400A.pdf#page=2)의 0.65 V 최소 문턱은 250 µA 기준이며, 게이트 누설 시험 조건은 25 °C, VDS 0 V, VGS ±12 V입니다.
단선 직후의 전하, 온도와 표면 누설은 별도입니다. U1.13은 이제 Q3와 R73이 구동합니다.
실제 전원 순서, 단선·리셋 시 [U1](https://www.ti.com/lit/ds/symlink/sn74lvc10a.pdf#page=4)의 입력 전이와 TP6 및 버스 차단 시간은 실측해야 합니다.

## 드릴 및 별도 조립

두 ZIP의 Excellon 가공 좌표와 공구 지름을 원본 PCB와 대조했습니다.

| 구분 | 지름 (mm) | 수량 |
| --- | ---: | ---: |
| PTH | 0.300 | 482 |
| PTH | 0.700 | 2 |
| PTH | 0.750 | 25 |
| PTH | 0.900 | 6 |
| PTH | 1.000 | 17 |
| PTH | 1.050 | 101 |
| NPTH | 3.200 | 4 |

- J1은 12 V용 XH-2P입니다. J2는 무전압 접점용 **RUN ONLY XH-3P**(SMW250-03)이며 1번은 RUN_SEND, 2번은 NC, 3번은 EXT_INTLK_RET입니다. J2.3에서 D7 캐소드까지 F.Cu 직선은 4.100 mm이고 비아는 없습니다.
- J1·J2·J7–J10·J15·J24의 SMW250 25개 홀과 J11·J12의 Morpho 76개 홀은 Ø1.05 mm입니다. PS1·PS2의 6개 홀은 Ø0.90 mm입니다.
- J13·J14의 간격은 20.32 mm입니다. J16에는 2.54 mm 1×9 암소켓을 장착합니다. BMI088V1.0을 SPI로 설정하고 VCC를 서쪽 사각 패드 1, INT3을 동쪽 패드 9에 맞춥니다.
- J23은 PH-3P이며 가운데 핀을 비웁니다. J25는 PH-2P입니다. U4–U7과 R35–R39는 Top 실장품입니다.
- 남은구매BOM CSV는 원본 그대로 해시를 기록했습니다. L3의 수동 조립 품목은 [4채널 BOM](../../bom-4ch.csv)과 대조합니다.
