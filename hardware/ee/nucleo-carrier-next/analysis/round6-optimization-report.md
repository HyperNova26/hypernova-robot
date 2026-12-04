<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# Round 6 Hardening & Trade-Off Optimization Report (`Rev R6`)

- **Date**: 2026-12-04
- **Base Commit**: `9da6cf5` (`Rev R5`) → Upgraded to **`Rev R6`**
- **Parallel Codex (`gpt-6.2-astra`) Workers**:
  - `r6-copper-audit` (`verifier`, `high`, `read-only`): `01a23ebe-ec8f-7d52-a2b1-f5b68af49828`
  - `r6-power-script` (`worker`, `high`, `workspace-write`): `01a23ebe-f139-7ff3-90aa-086216dc3c53`
  - `r6-moonshot-cost-size` (`moonshot`, `xhigh`, `read-only`): `01a23ebe-f478-7890-afd5-c593e2b15c11`

---

## 1. Copper IR Drop Progression (`R4B → R5 → R6`)

`r6-copper-audit` extracted actual filled `In1.Cu` Gerber copper (17.5 µm inner, 35 µm outer, `ρ = 2.07×10⁻⁸ Ω·m @ 70 °C`, depth-apportioned `1.36 mΩ` via barrel):

| Path | R4B (`1dda357`) | R5 (`9da6cf5`) | **R6 (w/ wide `F.Cu` straps)** | Script Budget | Status |
| :--- | ---: | ---: | ---: | ---: | :---: |
| `E5V_RAW`: `L1.2 → U3.1` (`380 mA`) | `11.42 mV` | `12.18 mV` | **`3.82 mV`** (`2.0 mm` strap) | — | — |
| `E5V`: `U3.6 → J11.6` (`380 mA`) | `20.42 mV` | `1.43 mV` | **`~1.43 mV`** (`In1.Cu` plane) | — | — |
| **`E5V` Total (`L1.2 → CN7-6`)** | `31.84 mV` | `13.62 mV` | **`~5.25 mV`** *(6.1× ↓)* | **`9.50 mV`** | **PASS** |
| `R14.1` Kelvin sense offset vs `J11.6` | `+17.30 mV` | `+0.82 mV` | **`~+0.82 mV`** *(21× ↓)* | — | **PASS** |
| `COMM_RAW`: `L2.2 → F2.1` (`460 mA`) | `6.26 mV` | `6.43 mV` | **`2.00 mV`** (`1.8 mm` strap) | — | — |
| `COMM_3V3`: `F2.2 → J3..J6.1` (`115 mA/ch`) | `15.69–15.86 mV` | `1.06–1.12 mV` | **`~1.12 mV`** (`In1.Cu` plane) | — | — |
| **`COMM` Total (`L2.2 → BOB`)** | `21.95–22.12 mV` | `7.50–7.55 mV` | **`~3.12 mV`** *(7.1× ↓)* | **`4.60 mV`** | **PASS** |
| `R24.1` Kelvin sense offset vs `BOB` | `+22.05 mV` | `+0.02–0.08 mV` | **`~+0.08 mV`** *(275× ↓)* | — | **PASS** |

- **`In1.Cu` Stackup Cleanup**: Replaced unused floating `VIN12_PROT` zone (`X=41.5..70.0`, which had zero `VIN12_PROT` pads) with a **`GND` shield plane** directly beneath `NUCLEO-G474RE` and `ToF 2`, eliminating all `isolated_copper` DRC warnings.
- **500 kHz Buck HF Input Decoupling Loops**: Moved `C4 (100 nF)` & `C3 (10 µF)` directly below `U2.3 (VIN)` and `C13` & `C12` directly below `U4.3 (VIN)` with textbook `source → bulk cap → HF cap → IC VIN` direct copper straps (slashed `~14.5 mm` detour loop down to `~3.4 mm` direct!).
- **Return Via Stitching**: Expanded `stitch_returns()` fallback search radius (`0.95..4.0 mm`); `In2.Cu` remains one solid contiguous `GND` plane (`~40,184 mm²`, zero routed tracks).
- **Embedded Zone Fills**: Saved `.kicad_pcb` via `kicad-cli pcb drc --refill-zones --save-board` (**129 cached `filled_polygon` records**).

---

## 2. `AUD-07` RS-485 Reverse Feed — **FIXED in `Rev R6` (Option A)**

Added **1× `D13` (`MBR0520LT1G`, 20 V 0.5 A Schottky, `SOD-123`)** between `COMM_3V3` (anode) and `RN5.1` (cathode), and updated `RN5`/`RN6` from `390 Ω` (`4605X-101-391LF`) to **`330 Ω ±2%` (`4605X-101-331LF`)** (`+1` part, `+2` solder joints, `~$0.10 [EST]`).

| `RN5`/`RN6` | No Diode | `Vf=0.20 V` | `Vf=0.25 V` | `Vf=0.30 V` | **`Vf=0.35 V`** | Max `Vf` for `>200 mV` |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `390 Ω` (R5) | `213.86 mV` | `200.22 mV` | `196.81 mV` | `193.40 mV` | `189.98 mV` | `< 0.203 V` |
| `360 Ω` | `230.37 mV` | `215.68 mV` | `212.00 mV` | `208.33 mV` | `204.65 mV` | `< 0.413 V` |
| **`330 Ω` (R6)** | `249.65 mV` | `233.72 mV` | `229.74 mV` | `225.76 mV` | **`221.78 mV`** | **`< 0.623 V`** |

- Formula: `RL = 118.8 || 118.8 || 3000 = 58.2467 Ω`, `V(A-B) = (3.135 − Vf) × RL / (2 × 1.02 R + RL)`.
- Worst-case `330 Ω` element power @ `3.465 V`: **`37.125 mW`** (`≤ 63 mW` 0402 screen; SIP5 package `148.5 mW << 630 mW` typical).
- Reverse feed when `COMM_3V3 = 0 V` and remote motor bus drives `A = 3.3 V`: **`8.46 mA/ch` (`33.85 mA` 4ch) → `<10 µA` leakage** (`~30 mV` pull on `COMM_3V3` through divider load).
- *Note*: Small-signal differential load drops slightly to `53.435 Ω` (vs nominal `54 Ω`); verify far-end RS-485 amplitude and `MBR0520LT1G` cold/hot `Vf`/`IR` datasheet corners during bench test (`[BENCH]`).

---

## 3. `AUD-09` `E5V` Post-`U3` Capacitance Trade-Off (Why `C10 = 10 µF` Kept Pending Bench!)

`r6-moonshot-cost-size` proved **a fundamental startup vs. collapse trade-off** with `TPS2553DBVR-1` (`I_OS,min = 390.87 mA`, latch-off blanking `t_IOS,min ≈ 4–5 ms` conservative):

| `C10` Candidate | `C10+C11` Min/Max (µF) | Discharge `dV/dt` (`mV/µs`) | `1.91 µs` Drop (`mV`) | No-Load Startup (`ms`) | Full `380 mA` Startup (`ms`) |
| :--- | :---: | ---: | ---: | ---: | ---: |
| **`10 µF` (current `R6`)** | `9.09 / 11.11` | `41.80` | `79.85` | **`0.149`** | `5.368` |
| `22 µF` (1206, in BOM) | `19.89 / 24.31` | `19.11` | `36.49` | `0.327` | `11.745` |
| `100 µF` (6.3 V polymer) | `80.09 / 120.11` | `4.75` | **`9.06`** | `1.613` | `58.029` |
| `330 µF` (`6SVPC330M`) | `264.09 / 396.11` | `1.44` | `2.75` | **`5.320` (RISK!)** | `191.374` |

- **Key Takeaway**: Do **NOT** install `330 µF` after `U3` (risks permanent cold-start latch-off even at zero load!). `100 µF` (ESR `≤ 18.26 mΩ`) is viable **only** if Nucleo cold-start draw stays `< 233 mA` during the first `4 ms`. Measure real Nucleo MB1367 onboard capacitance + `E5V` step collapse on oscilloscope during Step 3 bench test (`[BENCH]`).

---

## 4. Board Area Utilization & Future Compact 4L Option

- **Current `Rev R6` (`220 × 190 mm = 418.0 cm²`)**:
  - Raw pad + courtyard union: **`7,631.8 mm²` (`18.3%`)**.
  - Including conservative Nucleo assembly envelope, `BMI088` 3 mm keepout, and `FA249` body: **`38.7%`**.
  - *Advantage*: Extraordinarily spacious hand-soldering (`A02` min = **`2.034 mm`**, zero tight corners, per `A05` "no size limit").
- **Verified Compact Candidate (`200 × 170 mm = 340.0 cm²`, `−78 cm²` = `−18.7%`)**:
  - In-memory placement check confirmed `A02` min **`2.100–2.210 mm`** (incl. `D13` + `Ø6.3 mm` cap), Nucleo envelope gap `2.325 mm`, `J16` keepout gap `2.700 mm`.
  - **2-Layer NOT Recommended**: Violates `requirements.md P06` and compromises 4 Mbps RS-485 × 4 return planes and tight `E5V`/`COMM_3V3` IR drop margins (`9.5 / 4.6 mV`).
  - If the team wants to reduce bare PCB fabrication cost further before ordering, re-routing into `200 × 170 mm` (4-layer HASL Lead-Free) is straightforward in `build_pcb.py`.

---

## 5. Upgraded Power Margin Verifier (`27 → 35` Checks, ALL PASS)

- Added `WIN-M1..M4` (`MCU_3V3` `3.0–3.6 V`), explicit **`4.7 MΩ ±1%` UV hysteresis (`R18/R23/R28`)** on all 3 rails (`7.723 / 1.685 / 1.799 mV`), `F07-1/2` (`ML-X120 SYNC` `1.805–2.333 mA`, `8.085 mW`), `D08-1/2` (`R49=470 Ω` `2.417 V ≥ 0.7×VDD`, `25.803 mW`), `TPS2553-1` provenance comments, and honest `[BENCH]` blocks (`E5V_RAW` `1.35–2.95 V` brownout band + `AUD-09` dynamic collapse table).
- `F03-1` updated for `D13 (Vf=0.35 V) + 330 Ω` → **`221.776 mV > 200 mV` (`+21.78 mV` margin)**.
- Tightest deterministic margin: `WIN-C1b` (80 mm harness) **`+7.45 mV`**; socket build `WIN-C1` **`+11.95 mV`**.
