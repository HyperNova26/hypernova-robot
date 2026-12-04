<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Next — Bare PCB Fabrication Package (`Rev R7`, Compact `180 × 150 mm`)

> **⚠️ `[FAB-HOLD]` 발주 전 필수 실물 확인 1건**
>
> 보유 중인 **DeviceMart `FA249` (SOIC-08 → DIP-08 변환기판, `23 × 10 mm`)**의 두 1×4 헤더 열 중심 간격을 **캘리퍼스 또는 브레드보드**로 실측한 뒤 발주하세요.
> - 제품 사진(`05_SOIC08_변환기판.jpg`) 정사 보정 결과 `~20.56–20.88 mm`로 확인되어 `Rev R7`은 **`20.32 mm` (`0.800 in`, 브레드보드 8칸)**로 잠정 배치했습니다 (`J13` `X=134.00`, `J14` `X=154.32`).
> - 실측값이 `20.32 mm`와 다르면 `scripts/build_pcb.py`의 `J14` `X` 좌표 1줄만 수정하고 재빌드·5대 게이트 재실행 후 발주하세요.

## JLCPCB / 표준 4층 베어 PCB 발주 사양 (`D-01`: PCBA 미신청, 손납땜)

| 항목 | 지정 값 |
| :--- | :--- |
| 업로드 파일 | **`nucleo-carrier-next-gerber-drill.zip`** (16개 Gerber/Excellon/Job 파일, ~1.01 MB) |
| 레이어 수 | **4 Layers** (`F.Cu / In1.Cu / In2.Cu / B.Cu`) |
| 스택업 순서 | `L1(F.Cu, Signal/GND) — Prepreg 0.18 — L2(In1.Cu, E5V / GND / MCU_3V3 / COMM_3V3) — Core 1.115 — L3(In2.Cu, Solid GND) — Prepreg 0.18 — L4(B.Cu, Signal/GND)` |
| 보드 치수 | **`180.00 × 150.00 mm`** (`270.0 cm²`, 기존 `220×190` 대비 **`−35.4%`**, 모서리 R3.0 mm, M3 NPTH Ø3.2 mm × 4) |
| 보드 두께 | **1.60 mm** (FR-4) |
| 외층 / 내층 동박 | **1 oz (35 µm)** / **0.5 oz (17.5 µm)** |
| 최소 선폭 / 간격 | 0.20 mm / 0.15 mm (`U1` TSOT-23-8 패드 기준 — JLCPCB 표준 0.127 mm 이상 여유) |
| 최소 비아 | Ø0.55 mm / 드릴 Ø0.30 mm |
| 표면 처리 | **ENIG** (권장, 0402·1.27 mm 평탄도 우수) 또는 **HASL Lead-Free** (저가 대안) |
| 솔더마스크 / 실크스크린 | Green / White (양면 실크스크린 포함) |
| PCB 어셈블리 (PCBA) | **OFF (베어 PCB만 발주)** |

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
