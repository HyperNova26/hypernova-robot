<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite · Rev L2

2026-12-12 · KiCad 10.0.6 · 150 × 115 × 1.60 mm · JLC04161H-7628 · four layers · Top SMD only · zero 0402

**CAD verification passed. Physical bring-up is pending.** The four-channel [Stage 3 package](kicad/fab/pcba-stage3/pcba_stage3_audit.md) uses a lower-left origin. Use its ZIP, BOM and CPL together. The [bare-board package](kicad/fab/README.md) includes separate previews and a 1:1 print. Verify availability and feeder fees at order time. The old price estimates under `docs/` describe L1.

## Verified changes

| Metric | L1 | L2 |
|---|---:|---:|
| 1ch pieces / solder joints | 100 / 363 | 105 / 374 |
| 4ch pieces / solder joints | 124 / 426 | 135 / 449 |
| 4ch populated references / total footprints | 119 / 129 | 130 / 145 |
| Top SMD placements / paste lands / SKUs | 86 / 224 / 26 | 97 / 246 / 24 |
| Via drills intersecting / tangent to SMT copper | 18 / 22 | 0 / 0 |
| All vias / drills below 0.15 mm SMT clearance | 1,031 / 48 | 556 / 0 |
| Minimum copper / SMD body edge gap, mm | 0.400 / 1.625 | 0.600 / 2.850 |
| 12 V / regulated power traces, mm | 0.60 / 0.60 | 1.60 / 1.20 |
| J1 → PS1 / PS2 series vias | 20 / 12 | 0 / 0 |
| C10.1 → J16.1, mm / vias | 41.4627 / 4 | 3.9500 / 0 |
| J25.2 → R62.1, mm / vias | 178.5875 / 18 | 3.9875 / 0 |

Lengths follow track centers and exclude barrel depth. Body gaps include F.Fab stroke width. Composite sockets count as two pieces. Holes, probes, plug-ins and harnesses are excluded. All **76/76** Morpho pin names and nets match R7. CN10.1/2 retain INA_SDA/SCL as unloaded contacts without J21. Only J2 and J23 change keying across retained interfaces.

- R64–R67 hold module DE low at 2.2 kΩ. R13/R16 use 2.2 kΩ on PA15/PB4. A 25 kΩ pull-up gives 0.267 V at 3.3 V or 0.294 V at 3.6 V with the pulldown at +1%. Each B5819W SL (D13–D16) feeds its own 330 Ω A bias. Fit R35–R38 upright and R39 flat.
- J2 closes E5V through R1 (470 Ω) into R2 ∥ R68 (687.5 Ω). HIGH is 2.970 V nominal and 2.798 V at 4.75 V with adverse 1% resistors. The calculated 500 pF discharge to 0.8 V falls from 1.444 to 0.451 µs. Measure full bus release separately. R47 limits initial AO3400A gate drive to about 10 mA at 3.3 V. R48 remains 1 kΩ.
- Both bucks have 22 µF / 25 V on VIN, raw output and fused output. F2/F3 use [C692149](https://www.lcsc.com/product-detail/C692149.html). At 65 mΩ and 300/460 mA, the drops are 19.5/29.9 mV. With −4% outputs this leaves 4.7805/3.1381 V **before** copper and contact losses. COMM has just 3.1 mV left above 3.135 V. Confirm loaded margins and effective MLCC capacitance.
- The SS34 has separate heat spreaders. F3 uses three parallel In1 taps at least 5 mm inside COMM. In2 is GND. The outer GND fills use thermal relief on front SMT lands. C8–C10 sit beside their modules and J24/J25 have local input protection. F1 uses the existing Stage 3 ASMD1812-200-30V selection. Its 3D body is an approximate envelope.

## Bring-up checklist

1. Isolate motor power and keep the independent cutoff active. Check shorts, PS1 5 V / PS2 3.3 V orientation (VIN, GND, OUT), and [JP5 pins 5–6 for E5V](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=19). Disconnect USB before applying 12 V. **J1 and J2 both accept XH-2.** Mark harnesses. J1.1 is +12 V, J1.2 GND. J2 takes only a dry contact. J23 PH-3 uses 3V3 / NC / SW. J25 PH-2 is auxiliary sensing.
2. Current-limit the supply. Use TP1/10/11 for ground. Check TP2 protected VIN, TP3 E5V, TP4 COMM and TP5 MCU. Verify ≥4.75 V at CN7.6 and ≥3.135 V at the farthest BOB under load, including start-up, brownout and rail loss.
3. Open [SB6](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=23) for PA5 IMU SCK. Select **SWD-only before PB2**. Preload PB2 and all DE outputs LOW before enabling GPIO drive. Enable the PWR clock and set `PWR_CR3.UCPD1_DBDIS = 1` before sampling dock inputs. The [STM32G474 CMSIS header](https://github.com/STMicroelectronics/cmsis-device-g4/blob/master/Include/stm32g474xx.h) names the mask `PWR_CR3_UCPD_DBDIS`.
4. Remove each BOB’s R4 and fit its external 10 kΩ RTS pulldown. Verify TP7 LOW with RUN open and HIGH closed. Scope TP8 (PB2), TP9 (NRST), TP6 (HIGH disables TX), RTS and bus release on each leg. Check reset, harness disconnect, idle bias, **Unitree A/B polarity**, and both bus terminators before enabling transmission. Verify CAN, IMU, piezo, dock and auxiliary inputs.

## Reproduce

From this directory run KiCad’s bundled Python with `-B` on `scripts/build_schematic.py`, `scripts/build_pcb.py`, `scripts/compare_r7.py ../r7-kicad` and `scripts/build_fab.py` in order. All four exited 0. ERC errors/warnings were 0/0. DRC violations/unconnected/parity were 0/0/0. [Geometry checks](kicad/fab/verification.json) measured a 0.225 mm minimum drill-to-SMT gap, 1.00/0.15 mm minimum lettering height/stroke and zero ink collisions. Both logos, nine module envelopes (1.19 mm minimum gap), four washer exclusions and both SHA-256 manifests passed.
