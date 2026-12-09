<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Next — Bare PCB Fabrication Package (`Rev R7`, Compact `180 × 150 mm`)

> **✅ 발주 가능 (`2026-12-04` `FA249` 실물 확인 완료 · `[FAB-HOLD]` 해제)**
>
> 보유 중인 **DeviceMart `FA249` (`F249`, `SOIC-8P`)**를 브레드보드(홈 미경유 세로 열)로 실측한 결과 **정확히 8칸 = `20.32 mm` (`0.800 in`, 중간 빈 구멍 7개)**로 `Rev R7` (`J13 X=134.00`, `J14 X=154.32`)과 일치하며, `1×4` 수헤더도 아래 방향으로 기납땜되어 있음을 확인했습니다. **`nucleo-carrier-next-gerber-drill.zip` 그대로 발주 가능합니다.** *(발주 직전 `check-1to1-print.pdf` A4 100% 대조 권장)*

## JLCONE / JLCPCB 4층 베어 PCB 발주 세팅 (`D-01`: PCBA OFF, 손납땜)

> **실크스크린 각인 반영 (`2026-12-10`)**: 실장 완료(Nucleo·BMI088·BOB-10124 4개·FA249·전체 부품 장착) 후에도 가려지지 않는 앞면 정중앙(`x=100, y=43.2`, `HyperNova EE` / `STM32 Nucleo Carrier Board`) + 앞면 상단(`HyperNova EE | STM32 Nucleo Carrier Board`) + 뒷면 오픈 영역(`HyperNova EE` / `STM32 Nucleo Carrier Board`) 반영 완료, 임시 문구 및 리비전/규격 표기 제거 완료.
> **주문번호 마킹**: JLCPCB/JLCONE은 2026년 5월 이후 `Mark on PCB → Remove Mark`가 **기본값·무료(`$0.00`)**이므로 별도 `JLCJLCJLCJLC` 문구를 넣지 않았습니다.

| JLCONE 항목 | 지정 값 | 비고 |
| :--- | :--- | :--- |
| 업로드 파일 | **`nucleo-carrier-next-gerber-drill.zip`** (16개 파일, ~997 KB) | ZIP 루트에 Gerber 11 + Job 1 + Excellon PTH/NPTH 4 |
| Base Material | **FR-4** (Standard Tg 135–140°C) | 기본값 |
| Layers | **4 Layers** (`F.Cu / In1.Cu / In2.Cu / B.Cu`) | 자동 인식 확인 |
| Dimensions | **`180.00 × 150.00 mm`** (`270.0 cm²`, 모서리 R3.0 mm, M3 NPTH Ø3.2 mm × 4) | 자동 인식 확인 (`180×150` ±0.05 mm) |
| PCB Qty | **5** (최소 수량 권장; 여분 필요 시 10) | 1ch 검증용 1장 + 4ch/예비 |
| PCB Thickness | **1.6 mm** | `JLC04161H-7628` 표준 4층 스택업 기준 |
| Layer Stackup | `L1(F.Cu) — 0.18 — L2(In1.Cu, 전원분할) — 1.115 — L3(In2.Cu, Solid GND) — 0.18 — L4(B.Cu)` | Specify Stackup(Impedance) **No** |
| Outer / Inner Copper | **1 oz (35 µm)** / **0.5 oz (17.5 µm)** | 기본값 |
| PCB Color / Silkscreen | **Green / White** (기본 무료) 또는 **Black / White** (`+$8.00`) | Green 최단·무료, 납기 동일 3–4일 |
| Surface Finish | **ENIG** (권장, `+$14.00`, 0402·1.27 mm 평탄도 우수) 또는 **LeadFree HASL** (저가) | JLCONE 앱 기준 Green+HASL `$45.40~` / Green+ENIG `$59.40~` |
| Via Covering | **Plugged** (기본값, `$0.00`) | 4층 기본 무료 |
| Mark on PCB | **Remove Mark** (기본값, `$0.00`) | 공장 마크 없이 깔끔하게 제작 |
| Confirm Production File | **Yes** (무료) | 제작 전 최종 거버 이미지 확인 권장 |
| 배송 (한국, 0.59 kg) | **UPS Worldwide Express Saver (`$9.19`, 3–5영업일)** 권장 | 기본 선택된 DHL(`$32.40`)에서 변경 시 `$23.21` 절약 |
| PCB Assembly (PCBA) | **OFF (베어 PCB만 발주)** | 손납땜 진행 |
| Stencil | **OFF** | 손납땜 진행 |
| 최소 선폭 / 간격 / 비아 | 0.20 mm / 0.15 mm / Ø0.55 mm (드릴 Ø0.30 mm) | JLCPCB 표준 규격 내 여유 |

## 포함 파일 목록

- [`nucleo-carrier-next-gerber-drill.zip`](nucleo-carrier-next-gerber-drill.zip) — 발주 업로드용 Gerber + Excellon 드릴(PTH/NPTH 분리) + 드릴맵 + `.gbrjob` (16개)
- [`check-1to1-print.pdf`](check-1to1-print.pdf) — **1:1 실寸 인쇄용(일반 A4 100% 배율 가능!) 실물 대조 도면**
- [`nucleo-carrier-next-pos.csv`](nucleo-carrier-next-pos.csv) — 참고용 부품 좌표표(CPL)
- [`render-top.png`](render-top.png) / [`render-bottom.png`](render-bottom.png) / [`render-iso.png`](render-iso.png) — 3D 렌더링 미리보기
- `layer-{F.Cu,In1.Cu,In2.Cu,B.Cu}.svg` — 구리층별 벡터 도면
- [`SHA256SUMS.txt`](SHA256SUMS.txt) — 핵심 산출물 15종 SHA-256 무결성 해시

## 검증 결과 (`Rev R7`, KiCad `10.0.6`)

- **ERC** (`--severity-all`): **0 errors / 0 warnings** (`165` refs, `575` 동박 패드)
- **DRC** (`--all-track-errors --schematic-parity --refill-zones --save-board --severity-all`): **0 violations / 0 unconnected / 0 parity** (`3,334` segs, `799` vias, **147개** 채움 폴리곤 `.kicad_pcb` 내장)
- **A02 0402 간격** (`≥ 1.50 mm`): **0 violations** (7,140쌍, 최소 **`1.990 mm`** `R13–C18`, 여유 `+0.490 mm`)
- **전원·보호 마진 (`verify_power_margins.py`)**: **35 PASS / 0 FAIL** (`D13`+`330 Ω` 유휴 `221.8 mV`, `E5V ~4.11 mV`, `COMM ~3.12 mV`)
- **BOM 실장 수량 (`D-10` 첫 통전 1ch)**: 139 refs / **141 실물 부품 / 518 납땜점** (`bom-1ch.csv`, `docs/bom-shopping-guide.md`)
