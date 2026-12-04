<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# Round 5 Independent Adversarial Audit Report (`nucleo-carrier-next`)

- **Audit Date**: 2026-12-04
- **Audited Baseline Commit**: `1dda357` (Round 4B, KiCad 10.0.6 — 0 ERC / 0 DRC / 0 parity / 0 A02)
- **Auditor**: OpenAI Codex (`gpt-6.2-astra`, `reasoning_effort=xhigh`, `sandbox=read-only`), spawned as `r5-adversarial-audit` (`thread_id: 01a23dc4-db3e-7e22-9a69-3259dd3155d3`) with 3 internal specialist subagents:
  - Geometry & pin map (`01a23dc5-0f30-7912-9435-03325cabcb53`)
  - Semiconductors, backfeed & logic (`01a23dc5-226a-72b3-b99a-46f1a512abe7`)
  - Routed copper, planes & IR drop (`01a23dc5-3933-7100-932c-6ff74b59bde3`)
- **BOM Audit Companion**: `r5-bom-audit` (`high`, `read-only`, `thread_id: 01a23dcb-9b64-7862-bcbd-61a9f933fb6b`) → saved to [`docs/bom-shopping-guide.md`](../docs/bom-shopping-guide.md)
- **Baseline Verdict (`1dda357`)**: **`BLOCKED — CRITICAL BUGS FOUND`** (KiCad DRC/ERC was 0/0, yet real hardware/mechanical/datasheet issues existed!)

---

## Executive Summary & Round 5 Disposition

| ID | Severity | Area | Finding on Baseline `1dda357` | Round 5 Action |
| :--- | :--- | :--- | :--- | :--- |
| **AUD-01** | **CRITICAL** | `FA249` (`J13`/`J14`) | Cached product photo `05_SOIC08_변환기판.jpg` (`23 × 10 mm`) shows the two 1×4 rows at the **short ends** (`~20.56–20.88 mm` rectified), **NOT `7.62 mm`** (~13 mm mismatch!). | **FIXED (provisional) + `[FAB-HOLD]`**: Repositioned `J14` to **`20.32 mm` (`0.800 in`)** from `J13` + added `23 × 10 mm` silkscreen outline. **Mandatory physical caliper check before bare PCB order!** |
| **AUD-02** | **CRITICAL** | `ML-X120` SYNC (`J22`, `R42`/`R43`) | `ML-X_User_Guide.pdf §1.2.4.3 p.12` specifies an **open-collector optocoupler** (emitter→`GND`, requires pull-up to `3.3 V`, `1–10 mA`, example `1,375 Ω`). Baseline `R43 = 10 kΩ` pulled `PA0` **down to `GND`**, so `PA0` could never see a valid High! | **FIXED**: Rewired `R43` as **`1.5 kΩ` pull-up `MCU_3V3 → SYNC_IN`** (`RC0402FR-071K5L`, `I_C ≈ 2.07 mA @ 3.3 V`, `8.0 mW << 63 mW`). Eliminates backfeed too (optocoupler only sinks to `GND`). |
| **AUD-03** | **CRITICAL** | `E5V` loss vs `FAST_OK` (`U5/U6/U7`, `R29`) | `U5/U6/U7` were powered from **protected `E5V`**, while `R29` pulled `FAST_OK` to `COMM_3V3`. If `U3 (TPS2553-1)` latched OFF while USB powered MCU and `COMM_3V3` stayed live, unpowered comparators could release `FAST_OK` HIGH while `J2` still saw `E5V_RAW` → **`OE_DE_n = L` (TX enabled with dead `E5V`)**! | **FIXED**: Moved `U5/U6/U7` (`REF3425`, `TLV9024`, `TLV9022`) + bypass caps (`C20/C22/C23`) supply to **`E5V_RAW`** (upstream of `U3`), while keeping `WIN_E_UV`/`WIN_E_OV` sensing protected **`E5V`**. If `U3` trips, `U6` stays powered and actively pulls `FAST_OK` LOW (`<2 µs`); if `E5V_RAW` collapses, `J2` (`E5V_RAW` divider) forces `U9.5` LOW! |
| **AUD-04** | **CRITICAL** | `E5V` & `COMM_3V3` copper IR drop | Baseline `In1.Cu` `E5V` island ended at `X=33.00`, missing `J11.6 (37.08, 81.96)` → 33.5 mm × 0.60 mm trace gave **31.84 mV** `E5V` drop (vs 9.5 mV budget, pushing `WIN-E1` to `−2.54 mV`!). `COMM_3V3` gave **22.07 mV** (vs 4.6 mV budget). | **FIXED**: Extended `In1.Cu` `E5V` island to `X=41.0` (covering `J11.6` directly) and `COMM_3V3` island to `X=131.0` (covering `F2`, `C17/C18`, `J3..J6`), widened power trunks + parallel vias, and re-verified modeled DC drop in Round 5! |
| **AUD-05** | **MAJOR** | Reverse 12 V input (`D1`) | Unidirectional `D1 (SMBJ15A)` before `Q1/Q2` forward-biases under reverse input, shorting the source (`2 A` fuse `F1` may never clear on 8 W `RSDW08F-12`). | **FIXED**: Swapped `D1` to bidirectional **`SMBJ15CA`** (same SMB `DO-214AA` footprint; reverse `-12 V` cleanly blocked by `LTC4365` + `Q1/Q2`). |
| **AUD-06** | **MAJOR** | Docking feed `R49` margin | Common `R49 = 1 kΩ` drops 4 simultaneous closed contacts to `2.200 V` (and `1.696 V` on `PB6` with 5.1 kΩ UCPD dead-battery pulldown active). | **FIXED**: Lowered `R49` from `1 kΩ` to **`470 Ω`** (`RC0402FR-07470RL`, `25.5 mW` dead-short safe on 0402, `2.562 V` with 4 simultaneous inputs once firmware clears `PWR_CR3.UCPD_DBDIS`). |
| **AUD-07** | **MAJOR** | `RS-485` bias reverse feed (`RN5`) | `RN5` (`390 Ω`) ties `RS485_A1..4` to `COMM_3V3`. A remote driver holding `A=3.3 V` with `COMM_3V3=0 V` injects up to **8.46 mA/ch** (`33.85 mA` for 4ch). | **DOCUMENTED (Open Trade-off)**: Operational rule — do not leave motor buses powered while carrier `COMM_3V3` is off. Future rev can insert an ideal-diode/reverse-blocking PFET on `RN5.1` and re-bias for `V(A-B) > 200 mV`. |
| **AUD-08** | **MAJOR** | Buck high-side short OV | `LMR51420` high-side FET short could feed 12 V through `L1`/`L2`; `D2 (SMAJ6.0A)` / `D3 (SMAJ5.0A)` are transient TVS clamps, not continuous OV disconnects. | **DOCUMENTED (Open Trade-off)**: Intentional PoC simplicity per `D-01` (avoids dual extra `LTC4365` + FETs that failed P03 dropout margins in R3A). Add bench OV crowbar/disconnect in R6 if fault-containment policy demands single-FET short survival. |
| **AUD-09** | **MAJOR** | `E5V` dynamic collapse slope | Nominal capacitance downstream of `U3` (`C10/C11/C20/C22/C23`) is `~11.3 µF` (`33.6 mV/µs @ 380 mA` → `64.2 mV` in `1.91 µs`). Excluding Nucleo onboard caps, holding `≥4.750 V` from `4.766 V` trip needs `~44.1 µF` effective. | **PARTIAL MITIGATION + `[BENCH]`**: Added `C10` upgrade / Nucleo MB1367 onboard bulk note; must capture real `E5V` collapse slope + `TLV902x` overdrive delay on oscilloscope before enabling legs! |
| **AUD-10** | **MINOR** | Docs / BOM notes (`r5-bom-audit`) | Stale `1 MΩ` comments in `build_schematic.py` lines 449 & 805 (`R18/R23/R28` are already `4.7 MΩ`); `C24` 0805 X7R vs older draft 0603 C0G; `RN5/RN6 ±2%` tolerance; `FA249` male headers not in carrier CSV. | **FIXED**: Updated `build_schematic.py` comments to `4.7 MΩ` and documented all items in [`docs/bom-shopping-guide.md`](../docs/bom-shopping-guide.md). |
| **AUD-11** | **MINOR** | Visual / Ergonomic PCB Polish | `J22 (SYNC)` next to `L1`/`C8` (`E5V` buck); `TP4..TP7` only `~2 mm` from `U6/U7` pins; `R18/R23/R28` & `BMI088` silkscreen overlap; missing `BOB-10124`/`FA249` body outlines & `B.SilkS` markers. | **FIXED** in Round 5 `build_pcb.py` (`Rev R5`). |

---

## Verified OK Highlights (Raw KiCad Evidence)

1. **NUCLEO-G474RE Morpho (`J11`/`J12`) — Exact Rigid Transform (`det = +1`, NO mirror)**:
   - All **76 pads** satisfy `(Xnext, Ynext) = (Yp25 − 51, 188.10 − Xp25)` to floating-point precision, `det = +1`.
   - Center-to-center spacing: `60.960 mm` (`J11` odd/even `Y = 84.50 / 81.96`, `J12` odd/even `Y = 23.54 / 21.00`, `X = 32 + 2.54k`, `k = 0..18`).
   - USB points West (`-X`), `CN7` (`J11`) South, `CN10` (`J12`) North.
   - All STM32G474RE alternate functions (`UART4`, `USART1`, `USART3`, `UART5` + 4× DE, `FDCAN2`, `SPI1`, `I2C2/3`, `TIM2_CH1`, `TIM3_CH4`) verified against KiCad 10 STM32G474RETx symbol; `SWD`/`BOOT0`/`NRST`/`LPUART1 VCP` conflict-free; `PA15`/`PB4` have `RN1` `4.7 kΩ` external pulldowns.
2. **SparkFun `BOB-10124` (`J3..J6`) — Verified vs Official v10 EAGLE `.brd`/`.sch`**:
   - Face-up geometry confirmed; `JP9.4` drives `SP3485 /RE+DE` directly (active-high, NO inverter); `JP9.2=DI`, `JP9.3=RO`.
   - Idle differential `V(A-B)` = **`213.860 mV`** (`>200 mV` @ `3.135 V`, two `118.8 Ω` terminations, 4× `12 kΩ` receivers, `397.8 Ω` bias). Leaving SparkFun `R4 = 220 Ω` drops idle to `171.541 mV` → **must remove `R4` (keep `R3 = 330 Ω`) and fit external `10 kΩ` RTS pulldown**!
3. **CAN `TCAN3413DR` + `FA249` Pinout & Protection**:
   - CCW SOIC-8 numbering confirmed (`J13.1–4` = `TXD/GND/VCC/RXD`; `J14.1–4` rotated 180° = `VIO(MCU_3V3)/CANL/CANH/STB`). `RN7.4` pulls `STB` high (`10 kΩ` to `MCU_3V3`).
   - `TCAN3413` supports `VIO`, Standby (`STB`), ±10 kV IEC ESD, ±58 V bus-fault, ±30 V receiver common mode.
4. **Bosch `BST00767` (`BMI088` Shuttle, `J16`)**:
   - Component-side view confirmed (`P1.1–7` at `X=125`, `P2.1–9` at `X=142.78`, `1.27 mm` pitch, `17.78 mm` row spacing, right-handed `+X/+Y/+Z` silkscreen). `PS=GND` for gyro SPI mode; die `SDO1/SDO2` joined on shuttle; `P1.7` routes to die `INT3`.
5. **Active Semiconductors & Comparator Logic**:
   - All **26** board-mounted `D`/`Q`/`U` refs match between PCB pads, `netlist.json`, and schematic symbols.
   - `TLV9024DR` (`U6`) and `TLV9022DR` (`U7`) are **open-drain** outputs — safe wire-OR onto `FAST_OK` (zero push-pull contention).
   - `R18`/`R23`/`R28` (`4.7 MΩ`) feed the **non-inverting (`+`) UV inputs** (correct positive hysteresis!).
   - Ideal comparator thresholds (`VREF = 2.500 V`, `FAST_OK_H = 3.3 V`):
     - `E5V`: UV `4.7898 / 4.7975 V`, OV `5.175 V`
     - `MCU_3V3`: UV `3.0996 / 3.1013 V`, OV `3.505 V`
     - `COMM_3V3`: UV `3.1671 / 3.1689 V`, OV `3.435 V`
   - `U9 (74LVC30AD)` 8-input NAND outputs LOW (`OE_DE_n = L`, enabling `U10`) ONLY when all 8 inputs are HIGH.
6. **`In2.Cu` Solid GND Plane**:
   - Single contiguous contour **`40,205.51 mm²`** with **zero** routed tracks on `In2.Cu`. High-speed `SPI1`, `CAN`, `RS-485` `F.Cu` routes avoid `In1.Cu` split boundaries.
7. **BOM Internal Consistency (`r5-bom-audit`)**:
   - All **501 rows** across `bom-1ch.csv`, `bom-2ch.csv`, `bom-4ch.csv` verified against `164` `netlist.json` refs with **0 internal mismatches**. `4605X-101-...LF` confirmed bussed (common pin 1).

---

## Appendix — Raw Baseline Subagent Numbers (`1dda357`)

### Baseline Modeled Copper IR Drop (`1dda357`, BEFORE Round 5 Fix)

| Positive Copper Path | Baseline Modeled Drop | Script Budget |
| :--- | ---: | ---: |
| `E5V`: `L1.2 → U3.1` (`380 mA`) | `11.424 mV` | — |
| `E5V`: `U3.6 → J11.6` (`380 mA`) | `20.416 mV` | — |
| **`E5V` total to `CN7-6` (excl. switch/contacts)** | **`31.840 mV`** | **`9.500 mV`** *(EXCEEDED!)* |
| `COMM`: `L2.2 → F2.1` (`460 mA`) | `6.258 mV` | — |
| `COMM`: `F2.2 → J3/J4/J5/J6` (`115 mA` each) | `15.691–15.859 mV` | — |
| **`COMM` total to sockets (excl. fuse/contacts)** | **`21.949–22.117 mV`** | **`4.600 mV`** *(EXCEEDED!)* |

*(See Round 5 post-fix measurements in `STATUS.md` and `kicad/layout-summary.md`.)*

### Primary Local Evidence Referenced by Verifier
- `../tmp/hypernova-p25-design/sch/eagle/RS485_Breakout_v10.{brd,sch}`
- `../output/hypernova-p22-work/bom-bosch.pdf`
- `../PoC 브리핑 사진자료/05_SOIC08_변환기판.jpg`
- `../tmp/poc_validation_20261004/ML-X_User_Guide.pdf` (§1.2.4.3, p. 12)
