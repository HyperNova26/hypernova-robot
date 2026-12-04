# HyperNova Nucleo Carrier Next — 작업 체크포인트 (`STATUS.md`)

- **마지막 업데이트**: 2026-12-04 12:19 KST (**Round 7 `Rev R7` 완료 — `180 × 150 mm` (`−35.4%`) 축소 + 5대 게이트 0/0/0/0/0 + A4 1:1 출력 대응 + 발주 패키지 갱신**)
- **저장소 / 브랜치**: `HyperNova26/hypernova-robot` / `feat/poc-pcb-v1` (`nucleo-carrier-next/` 신규 폴더로 게시 · P2.4/P2.5 무수정 보존)
- **원본 보존**: `hardware/ee/nucleo-shield/` (P2.4), `hardware/ee/nucleo-shield-p25/` (P2.5) **무수정 보존 확인**
- **기준 요구사항**: `hardware/ee/nucleo-carrier-next/requirements.md` (초안 0.2)
- **로컬 KiCad**: `C:\Program Files\KiCad\10.0\bin\kicad-cli.exe` (**정확히 `10.0.6`**)
- **MCP 플러그인**: `codex-orchestrator` **`v2.1.0`** (누적 `gpt-6.2-astra` 워커 18개 기록)

---

## 🔄 다음 작업 (Quick Resume)

1. **`FA249` 실물 측정 완료 (`Q-10`, `[FAB-HOLD]` 해제 ✅)**: 보유 `DeviceMart FA249`(`F249`, `SOIC-8P`)를 브레드보드에 실측한 결과 **정확히 8칸 = `20.32 mm` (`0.800 in`, 중간 빈 구멍 7개)**로 `Rev R7` (`J13 X=134.00`, `J14 X=154.32`)과 일치, `1×4` 수헤더도 아래 방향 기납땜 확인됨. **`kicad/fab/nucleo-carrier-next-gerber-drill.zip` 그대로 발주 가능!**
   - 삽입 시 `F249` 글씨·IC 노치 위쪽, **흰 원(1번 핀) → `J13.1` (`CAN_TX`)** 방향 확인.
   - *(함께 확인된 보유 `BOB-10124 v10` 1개는 수헤더 긴 핀이 부품면 위쪽으로 납땜돼 있으므로, `J3–J6` 직접 장착 시 **긴 핀이 아래(`v10` 뒷면)로 향하게** 재납땜하거나 미납땜 보유품 사용 — 뒤집어 삽입 금지!)*
2. **보드 크기 확정 (`D-14`)**: `220 × 190 mm (418 cm²)` → **`180 × 150 mm (270 cm², −35.4%)`** 축소 완료 (Nucleo 하부 공백 유지, `A02` 최소 `1.990 mm`, **A4 1장 1:1 출력 가능!**). 더 줄이려면 `160 × 130 mm` (`−50.2%`) Nucleo 하부 SMD 배치 재도전 가능.
3. **1:1 종이 실물 대조**: `kicad/fab/check-1to1-print.pdf`를 **100% 배율(일반 A4 가능!)**로 인쇄해 `NUCLEO-G474RE`, `BOB-10124`, `FA249`, JST 커넥터 핀 일치 확인.
4. **1채널 첫 통전 부품 구매 (`D-10`)**: `docs/bom-shopping-guide.md` + `kicad/bom-1ch.csv` 기준 발주 (`D13 MBR0520LT1G` + `RN5/RN6 4605X-101-331LF` 반영 완료, 신규 BOM 약 `\$86 [EST]`).
   - **`BOB-10124`의 `R4(220 Ω)` 제거(`R3` 유지) + `JP9.4(RTS)–JP9.5(GND)` 외부 `10 kΩ` 풀다운** 필수!
5. **노션 갱신**: 별도 요청 범위에서 진행 (`feat/poc-pcb-v1` 게시 완료, `P2.4`/`P2.5` 보존).

---

## 원격 Q&A 보드

- 팀 내부 비공개 Google Docs Q&A 보드에 `Rev R7` 기준으로 동기화됨 *(개인 계정·문서 ID·임시보관함 ID는 저장소 정책에 따라 Git에서 제외)*.

---

## 5대 검증 게이트 최종 성적표 (`Rev R7`, `180 × 150 mm`, KiCad `10.0.6`)

| 게이트 | 도구 / 조건 | 결과 | 핵심 수치 |
| :--- | :--- | :---: | :--- |
| **Gate 1 — ERC** | `kicad-cli sch erc --severity-all` | **PASS** | **0 errors / 0 warnings** (`165` refs, `575` 동박 패드) |
| **Gate 2 — DRC** | `--all-track-errors --schematic-parity --refill-zones --save-board --severity-all` | **PASS** | **0 violations / 0 unconnected / 0 parity** (`3,334` segs, `799` vias, **147개** 채움 폴리곤 내장) |
| **Gate 3 — A02 0402 간격** | `check_a02_clearance.py --min-clearance 1.50` | **PASS** | **0 violations** (`7,140`쌍, 최소 **`1.990 mm`** `R13–C18`, 여유 **`+0.490 mm`**) |
| **Gate 4 — 전원·보호 마진** | `verify_power_margins.py` (standalone) | **PASS** | **35 PASS / 0 FAIL** (`MCU` 창 감시·`4.7 MΩ` 히스테리시스·`F07`·`D08`·`D13+330 Ω` `221.8 mV`) |
| **Gate 5 — 부품·납땜점** | `count_assembly.py --compare-p25` | **PASS** | **1ch: 141개 / 518점** (`-1 / -31` vs P2.5 4ch) · 2ch: 146/533 · 4ch: 156/563 (`0402` 46개) |

- **구리 전압강하 (`R4B → R5 → R6 → R7`)**:
  - `E5V` (`L1.2 → U3.1 → CN7-6`, `380 mA`): `31.84 → 13.62 → 5.25 →` **`~4.11 mV`** (`1.8 mm` 토우 직결, 예산 `9.50 mV`, **7.7× 저감**)
  - `COMM_3V3` (`L2.2 → F2.1 → J3..J6.1`, `460 mA`): `22.07 → 7.55 →` **`~3.12 mV`** (예산 `4.60 mV`, **7.1× 저감**)
- **`In1.Cu` 분할 구성**: `E5V (0.4..41.0)` | **`GND 쉴드 (41.5..65.0)`** | `MCU_3V3 (65.5..110.0)` | `COMM_3V3 (110.5..179.6)`.

---

## Round 5–6 적대적 감사 및 하드닝 해결 이력

- **`AUD-01` (CRITICAL, R5 수정 · 실물 확정 완료 ✅)**: `FA249` 열 간격 `7.62 mm → 20.32 mm` (`0.800 in`, 브레드보드 8칸 / 빈 구멍 7개 실측 일치).
- **`AUD-02` (CRITICAL, R5)**: `ML-X120 SYNC` `R43`을 `10 kΩ` 풀다운 → **`1.5 kΩ` 오픈컬렉터 풀업** (`1.805–2.333 mA`, `8.09 mW`).
- **`AUD-03` (CRITICAL, R5)**: `U5/U6/U7` 비교기 전원을 `E5V` → **`E5V_RAW`** 이관 (U3 래치오프 시에도 `<2 µs` 차단; `1.35–2.95 V` 브라운아웃 구간 `[BENCH]` 기록).
- **`AUD-04` (CRITICAL, R5+R6)**: `In1.Cu` 플레인 확장 + **`2.0 / 1.8 mm` 광폭 `RAW` 구리 스트랩**으로 `E5V ~5.25 mV` / `COMM ~3.12 mV` (양쪽 예산 이하 달성!).
- **`AUD-05` (MAJOR, R5)**: `D1` 단방향 `SMBJ15A` → **양방향 `SMBJ15CA`** 교체.
- **`AUD-06` (MAJOR, R5)**: `R49` `1 kΩ → 470 Ω` (4입력 동시 High `2.417 V ≥ 0.7×VDD`, 단락 `25.8 mW`).
- **`AUD-07` (MAJOR, R6 해결!)**: **RS-485 `RN5` 역급전 차단** — `D13 (MBR0520LT1G, SOD-123)` 직렬 추가 + `RN5/RN6` **`330 Ω ±2%` (`4605X-101-331LF`)** (`33.85 mA` 역류 차단, 유휴 `V(A−B) = 221.8 mV > 200 mV` @ `Vf=0.35 V`).
- **벅 입력 루프 & 귀환 비아 (R6)**: `C4/C3` → `U2.3` 바로 아래, `C13/C12` → `U4.3` 바로 아래 (`14.5 mm → 3.4 mm`), `stitch_returns()` `4.0 mm` 확장, `In1.Cu` 미사용 12 V 영역을 `GND` 쉴드로 전환.
- **문서·검증기 동기화 (R6)**: `verify_power_margins.py` **27 → 35항목**, `assembly.md`·`bench-test.md`·`harnesses.md`·`bom-shopping-guide.md`·`layout-summary.md`·`fab/README.md` 전수 갱신.

### 잔여 오픈 항목 (숨기지 않고 명시)
- **`AUD-01` (해결 ✅)**: 보유 `FA249`(`F249`) 열 간격 `20.32 mm` (8칸) 실측 확인 완료 (`2026-12-04`, `[FAB-HOLD]` 해제).
- **`AUD-08`**: 벅 하이사이드 FET 단락 시 연속 12 V OV 차단기 생략 (`D-01` PoC 단순화).
- **`AUD-09` (`[BENCH]`)**: `E5V` 급감 슬루 vs `TPS2553-1` 기동 래치오프 상충 (`330 µF`는 무부하 기동 `5.32 ms`로 래치 위험 → `C10 = 10 µF` 유지, 오실로스코프로 실측 후 결정; 상세 [`analysis/round6-optimization-report.md`](analysis/round6-optimization-report.md)).

---

## 확정된 사용자 결정 (`D-00` ~ `D-13`) & 자율 판단 (`A-01` ~ `A-04`)

- `D-00` 로컬 전용(`git push`·노션 금지), P2.4/P2.5 무수정 · `D-01` 베어 PCB + 팀 손납땜 + 보유품 우선 · `D-02` 독립 작업 우선 · `D-03` 클린-시트
- `D-04` 워커 2×`high` + 1×`xhigh` · `D-05` 로컬 커밋 허용 · `D-06` SIP5 공통단 허용 · `D-07` `FA249` + 2.54 mm 암소켓 · `D-08` 수동 RUN/CHG 교체 · `D-09` 자율 진행
- `D-10` 베어 PCB(PCBA 없음) + 첫 통전 `1ch` 우선 (`bom-1ch.csv`) · `D-11` 보유 `Pololu #4095` 우선 · `D-12` `BOB-10124` 암소켓 직결 + `ToF` PH 선 연결 · `D-13` `FA249` 수헤더 직접 납땜
- `A-01` `PB6` active-high `CHG_HEALTHY` · `A-02` `ToF XSHUT` 펌웨어 순차 초기화 · `A-03` `P04` 키드 `J2` 인터록 · `A-04` `220×190×1.60 mm` 4층 단면 실장·서향 USB·`TP1..TP8`·`PC1` 쿠폰

---

## Codex (`gpt-6.2-astra`) 워커 Thread ID 로그 (총 18개)

| 라운드 | 라벨 | 역할 | Effort | 상태 | Thread ID |
| :--- | :--- | :--- | :--- | :--- | :--- |
| R1 | `p25-inventory-pinmap` | `worker` | `high` | 완료 | `01a23d46-1675-7c71-9a05-6b9bee386f50` |
| R1 | `power-solder-opt` | `worker` | `high` | 완료 | `01a23d46-1a21-7280-8e3e-01c6dd79e41a` |
| R1 | `moonshot-minparts` | `moonshot` | `xhigh` | 600s *(서브 3/3)* | `01a23d46-1d43-7720-8a25-d23b2f63e795` |
| R2A | `cleansheet-power-pd` | `worker` | `high` | 완료 | `01a23d5b-8163-7593-8ae4-1f5b2458f630` |
| R2A | `cleansheet-a02-checker` | `worker` | `high` | 완료 | `01a23d5b-84f9-7eb1-be61-a287f0c8e60b` |
| R2A | `moonshot-kicad-blueprint` | `moonshot` | `xhigh` | 완료 | `01a23d5b-8826-7423-a200-90d4a7ad1a6b` |
| R3A | `r3a-counter-and-docs` | `worker` | `high` | 완료 | `01a23d6c-debf-79d3-b18c-f0a3ae417ce2` |
| R3A | `r3a-kicad-footprints` | `worker` | `high` | 완료 | `01a23d6c-d900-76e0-8ad0-1374abde1f50` |
| R3A | `r3a-power-verifier` | `worker` | `high` | 완료 | `01a23d6c-db89-75c0-8bae-83b5f6bca6ea` |
| R3B | `r3b-schematic-builder` | `worker` | `high` | 완료 | `01a23d82-c2d7-7290-9d94-f963952cdda9` |
| R4A | `r4-pcb-builder` | `worker` | `high` | 완료 | `01a23d97-fdd2-7ab3-af5a-e9cb8202cb87` |
| R4A | `r4-docs-and-flying` | `worker` | `high` | 완료 | `01a23d98-00fe-7dd1-b10a-bb4ad2c67336` |
| R4B | `r4b-morpho-complete` | `worker` | `high` | 완료 | `01a23db5-6d64-7da2-9456-0c0df1203788` |
| R5 | `r5-adversarial-audit` | `verifier` | `xhigh` | 900s *(서브 3/3)* | `01a23dc4-db3e-7e22-9a69-3259dd3155d3` |
| R5 | `r5-bom-audit` | `worker` | `high` | 완료 | `01a23dcb-9b64-7862-bcbd-61a9f933fb6b` |
| **R6** | **`r6-copper-audit`** | **`verifier`** | **`high`** | **600s *(서브 복구)*** | **`01a23ebe-ec8f-7d52-a2b1-f5b68af49828`** |
| **R6** | **`r6-power-script`** | **`worker`** | **`high`** | **완료** | **`01a23ebe-f139-7ff3-90aa-086216dc3c53`** |
| **R6** | **`r6-moonshot-cost-size`** | **`moonshot`** | **`xhigh`** | **600s *(서브 복구)*** | **`01a23ebe-f478-7890-afd5-c593e2b15c11`** |
| **R7** | **`r7-compact-clear`** | **`worker`** | **`high`** | **채택 (`180×150` 0/0/0)** | **`01a23efb-0874-7580-8596-0f704f81906e`** |
| **R7** | **`r7-moonshot-ultracompact`** | **`moonshot`** | **`xhigh`** | **미채택 (`160×130` 라우팅 미완)** | **`01a23efb-0cb3-7a81-a502-05c2835abd42`** |
