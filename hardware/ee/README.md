<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo 캐리어 PCB

## 현재 검토 중인 두 가지 버전 (하위 폴더 분리)

| 폴더 | 버전 | 크기 / 층수 | 부품 (1ch / 4ch) | 핵심 특징 |
| :--- | :--- | :---: | :---: | :--- |
| **[`nucleo-carrier-lite/`](nucleo-carrier-lite/STATUS.md)** | **Carrier Lite (`Rev L1` · 다이어트판)** | `150 × 115 mm` · 4층 | `100 / 124개` (`0402` **0개**) | **손납땜·구매 최소화** · 3핀 `Murata` 벅 암소켓 재활용 · `74LVC10` `<1 µs` 하드웨어 `RUN/NRST/PB2` 차단 · STM32 핀맵 100% 동일 |
| **[`nucleo-carrier-next/`](nucleo-carrier-next/STATUS.md)** | **Carrier Next (`Rev R7` · 풀스펙판)** | `180 × 150 mm` · 4층 | `141 / 156개` (`0402` 46개) | 온보드 벅 2개 + `LTC4365` + 3레일 정밀(`±0.1%`) `≤3 µs` 하드웨어 전압창 감시 풀옵션 |
| [`nucleo-shield-p25/`](nucleo-shield-p25/change-summary.md) | P2.5 시제품 검토본 (보존) | `121 × 99 mm` · 4층 | `142개` | 이전 외장 션트·독립 라이다 팩 검토본 |
| [`nucleo-shield/`](nucleo-shield/verification.md) | P2.4 보존본 | — | — | 초기 시제품 검토본 |

---

## Nucleo Carrier Lite (`Rev L1` · 다이어트판)

2026-12-11 작성된 **손납땜·구매 경량화 버전**입니다. 기존 `Rev R7`과 **STM32 Morpho 76핀 및 커넥터 핀맵을 100% 동일하게 유지**(미사용 `J21`만 제거, 펌웨어 수정 0줄)하면서, 극소형 `0402` 저항 46개와 온보드 스위칭 벅·3레일 아날로그 전압창 감시 회로를 덜어내 **`150 × 115 × 1.60 mm` 4층 단면 비겹침**으로 축소했습니다. `5 V / 3.3 V` 전원은 표준 3핀 암소켓(`Murata OKI-78SR` / `RECOM R-78E`)으로 재활용하고, `SN74LVC10A + SN74LVC244A + SN74LVC125A` 3개 SOIC IC로 `J2 RUN`·`NRST`·`PB2` 하드웨어 송신 차단(`<1 µs`)을 유지합니다. [작업 요약 및 검증 상태](nucleo-carrier-lite/STATUS.md)

| 팀 작업 | 파일 |
| --- | --- |
| 회로·PCB 검토 | [KiCad 10.0.6 프로젝트](nucleo-carrier-lite/kicad/nucleo-carrier-lite.kicad_pro) · [회로도 PDF](nucleo-carrier-lite/kicad/nucleo-carrier-lite-schematic.pdf) · [PCB 원본](nucleo-carrier-lite/kicad/nucleo-carrier-lite.kicad_pcb) · [R7 핀맵·전기 비교 스크립트](nucleo-carrier-lite/scripts/compare_r7.py) |
| 구매·조립 | [3장 최저가 구매 BOM (CSV)](nucleo-carrier-lite/docs/HyperNova_CarrierLite_3장제작_최저가_구매BOM.csv) · [구매 요약 (MD)](nucleo-carrier-lite/docs/HyperNova_CarrierLite_3장제작_최저가_구매BOM.md) · [1ch BOM](nucleo-carrier-lite/kicad/bom-1ch.csv) · [4ch BOM](nucleo-carrier-lite/kicad/bom-4ch.csv) |
| 제작·검증 | [Gerber·드릴 패키지](nucleo-carrier-lite/kicad/fab/README.md) · [JLCONE 업로드 ZIP](nucleo-carrier-lite/kicad/fab/nucleo-carrier-lite-gerber-drill.zip) · [A4 1:1 출력 PDF](nucleo-carrier-lite/kicad/fab/check-1to1-print.pdf) · [3D 앞면](nucleo-carrier-lite/kicad/fab/render-top.png) · [3D 입체](nucleo-carrier-lite/kicad/fab/render-iso.png) |

KiCad 10.0.6 기준 **ERC 0/0 · DRC 0/0 · 미연결 0 · 패리티 0 · 9개 플러그인 모듈 비겹침 확인 · `J2 RUN` `E5V` 분압 `2.801 V ≥ 2.0 V` PASS**입니다.

## Nucleo Carrier Next (`Rev R7` · 풀스펙 검토본)

2026-12-04 클린시트 설계본입니다. 기존 `P2.5`·`P2.4` 원본을 그대로 보존한 상태에서 **`180 × 150 × 1.60 mm` 4층 단면 실장(`F.Cu`)** 베어 PCB(팀 직접 손납땜, 0402 간격 `≥ 1.50 mm`, 최소 `1.990 mm`)로 새로 작성했습니다. `Pololu #4095`(12 V) 기반 분리 전원(`E5V` / `COMM_3V3`), RS-485 4채널(1ch 우선 실장), `FA249` CAN FD, `BMI088`, `VL53L1X` ×4, `ML-X120` SYNC, 도킹 상태 예약 헤더(`J24`)를 포함합니다. [작업 요약 및 검증 상태](nucleo-carrier-next/STATUS.md)

| 팀 작업 | 파일 |
| --- | --- |
| 회로·PCB 검토 | [KiCad 10.0.6 프로젝트](nucleo-carrier-next/kicad/nucleo-carrier-next.kicad_pro) · [회로도 PDF](nucleo-carrier-next/kicad/nucleo-carrier-next-schematic.pdf) · [PCB 원본](nucleo-carrier-next/kicad/nucleo-carrier-next.kicad_pcb) · [배치 요약](nucleo-carrier-next/kicad/layout-summary.md) |
| 구매·조립 | [구매 가이드](nucleo-carrier-next/docs/bom-shopping-guide.md) · [1ch BOM](nucleo-carrier-next/kicad/bom-1ch.csv) · [2ch BOM](nucleo-carrier-next/kicad/bom-2ch.csv) · [4ch BOM](nucleo-carrier-next/kicad/bom-4ch.csv) · [조립서](nucleo-carrier-next/docs/assembly.md) |
| 몸통·하네스 | [6S 도킹 요약 PDF (2p)](nucleo-carrier-next/docs/HyperNova_6S_도킹충전_설계안.pdf) · [요약 MD](nucleo-carrier-next/docs/HyperNova_6S_도킹충전_설계안.md) · [몸통 전력·도킹 상세](nucleo-carrier-next/docs/torso-power-and-docking.md) · [하네스·핀맵](nucleo-carrier-next/docs/harnesses.md) · [요구사항](nucleo-carrier-next/requirements.md) |
| 제작·검증 | [Gerber·드릴 패키지](nucleo-carrier-next/kicad/fab/README.md) · [A4 1:1 출력 PDF](nucleo-carrier-next/kicad/fab/check-1to1-print.pdf) · [벤치 시험표](nucleo-carrier-next/docs/bench-test.md) · [전원 마진 계산서](nucleo-carrier-next/analysis/power-margins-report.json) |

KiCad 10.0.6 기준 **ERC 0/0 · DRC 0/0 · 미연결 0 · 패리티 0 · A02 위반 0건(최소 `1.990 mm`) · 전원 마진 35/35 PASS**입니다. **보유 `DeviceMart FA249`(`F249`) 헤더 열 간격 `20.32 mm`(브레드보드 8칸, 빈 구멍 7개) 실물 확인 완료 — 베어 PCB 발주 가능** *(수헤더 기납땜 확인; 발주 직전 A4 1:1 출력 대조 권장)*.

## P2.5 시제품 검토본 (보존본)

현재 설계는 121 × 99 mm 4층 NUCLEO-G474RE 캐리어입니다. SparkFun BOB-10124를 처음 두 채널에 연결하고 최대 네 채널로 확장합니다. 캐리어와 Jetson의 CAN FD는 TCAN3413DR/FA249를 사용합니다. 몸통의 외장 션트는 6S 주 팩을 계측하고, 라이다는 독립 Anker 팩에서 20 V PD 계약 후 전원을 받습니다. [P2.5 변경 요약](nucleo-shield-p25/change-summary.md)

| 팀 작업 | 파일 |
| --- | --- |
| 회로·PCB 검토 | [KiCad 10.0.6 프로젝트](nucleo-shield-p25/nucleo-shield.kicad_pro) · [회로도 PDF](nucleo-shield-p25/P2.5-schematic.pdf) · [PCB 원본](nucleo-shield-p25/nucleo-shield.kicad_pcb) |
| 구매·조립 | [캐리어 실장 BOM](nucleo-shield-p25/carrier-bom.csv) · [완성 모듈·외장 부품 구매 BOM](nucleo-shield-p25/modules-and-mates.csv) · [조립서](nucleo-shield-p25/assembly.md) |
| 몸통·하네스 | [R10 션트 및 라이다 배치도](nucleo-shield-p25/mechanical/R10_전원_배치.png) · [고정 위치와 치수](nucleo-shield-p25/mechanical/R10_내부_배치안.md) · [몸통 배선표](nucleo-shield-p25/mechanical/R10_내부_배선표.csv) · [모터 전원·RS-485 배선도](nucleo-shield-p25/mechanical/motor-harness.svg) · [캐리어 핀맵과 하네스](nucleo-shield-p25/harnesses.md) |
| 제작·인수 | [Gerber·드릴과 내층 이미지](nucleo-shield-p25/fab/README.md) · [KiCad 검증 결과](nucleo-shield-p25/verification.md) · [전원 계산](nucleo-shield-p25/power-validation.md) · [시제품 벤치 시험표](nucleo-shield-p25/bench-test.md) |

KiCad ERC·DRC·미연결·회로도 대조는 모두 0건입니다. 라이다 원단 전압과 션트 고정부의 동작 여유는 설계 계산값이며, 제작·주행 판정에는 [라이다 실부하 시험](nucleo-shield-p25/mechanical/lidar-power.md)과 몸통 가조립 결과가 필요합니다.

## P2.4 보존본

2026-11-29 시제품 발주 전 설계 검토본입니다. NUCLEO-G474RE가 다리별 RS-485 버스 4개로 모터 12대를 제어합니다. KiCad 10.0.6에서 [전용 라이브러리를 포함한 프로젝트](nucleo-shield/nucleo-shield.kicad_pro)를 엽니다.

J17에는 부하가 걸린 상태에서 5.15–5.25 V인 안정화 전원을 연결합니다. F1과 LTC4364-2 공통 보호단을 지나 두 갈래로 나뉩니다. 한쪽은 J24에서 6 V로 승압한 뒤 U6·U14를 통해 Nucleo CN7-6과 J14-6에 전원을 공급합니다. 다른 쪽은 8핀 J23의 TI 벅을 통해 J19–J22의 RS-485 모듈 네 개에 전용 3.3 V를 공급합니다. Nucleo와 모듈은 GND를 공유합니다. 양쪽 전원이 유효하고 펌웨어의 공통 허용 신호와 채널별 DE가 켜져야 송신할 수 있습니다. J7–J11의 센서 전원은 Nucleo 3.3 V입니다. J11에는 1.27 mm 관통형 암소켓 두 줄을 손납땜하고 Bosch BMI088 셔틀을 직접 꽂습니다.

J14의 CAN FD 모듈을 통해 Jetson에 통신하고, 외장 션트와 J13의 INA228으로 얻은 측정값을 Jetson의 배터리 잔량 표시에 사용합니다. J15는 라이다 동기 입력이고 J16은 필수 경고음용 피에조입니다. 모터 전력·퓨즈·비상 차단은 외부 하네스에 두며, PA11의 J18은 기본 미실장입니다.

| 검토 자료 | 확인할 내용 |
| --- | --- |
| [전원 계산서와 시제품 시험표](nucleo-shield/power-validation.md) · [계산 재현 스크립트](nucleo-shield/check-power-margins.py) | CN7·원격 RS 전압 여유, 기동·저전압 감시, 핫플러그 보호 범위와 시험 조건 |
| [KiCad 및 제조 파일 검증](nucleo-shield/verification.md) | 검사 환경과 결과, 동박 사양, Gerber·드릴 검토본 |
| [캐리어 BOM](nucleo-shield/carrier-bom.csv) · [구매 BOM](nucleo-shield/modules-and-mates.csv) | 실장·DNP, 완성 모듈, 커넥터와 하네스 부품의 구매 조건 |
| [조립 안내](nucleo-shield/assembly.md) · [하네스 제작표](nucleo-shield/harnesses.md) | 조립면, 핀 순서, 선경·길이, 종단·센스선 보호 |

발주 결정은 설계팀 검토 후 진행합니다. 시제품 전원과 통신의 실측 결과를 양산 판단에 사용합니다. 전자 설계에는 CERN-OHL-S-2.0, 문서에는 CC BY 4.0을 적용합니다. [저장소 라이선스](../../LICENSE.md)
