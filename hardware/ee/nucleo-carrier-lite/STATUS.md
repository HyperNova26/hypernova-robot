<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite · Rev L2

2026-12-13 · KiCad 10.0.6 · 150 × 115 × 1.60 mm · JLC04161H-7628 · four layers · Top SMD only · zero 0402

**CAD verification passed. Physical bring-up is pending.** The four-channel [Stage 3 package](kicad/fab/pcba-stage3/pcba_stage3_audit.md) uses a lower-left origin. Use its ZIP, BOM and CPL together. The [bare-board package](kicad/fab/README.md) includes separate previews and a 1:1 print. Verify availability and feeder fees at order time. The old price estimates under `docs/` describe L1.

## Verified changes

2026-12-13 · YEONHO SMW250용 J1, J2, J7–J10, J15, J24의 PTH 24개를 Ø1.05 mm로, PS1·PS2 소켓의 PTH 6개를 Ø0.90 mm로 확대했습니다. 최소 환형 링 폭은 각각 0.325/0.375 mm, 인접 패드 간격은 0.800/0.890 mm입니다. `build_pcb.py`는 KiCad 10.0.6의 Connector_JST에서 이 기판에 쓰는 풋프린트만 프로젝트에 복사하고 XH 드릴만 변경합니다.

| Metric | L1 | L2 |
| --- | ---: | ---: |
| 1ch pieces / solder joints | 100 / 363 | 104 / 367 |
| 4ch pieces / solder joints | 124 / 426 | 134 / 442 |
| 4ch populated references / total footprints | 119 / 129 | 130 / 145 |
| Top SMD placements / paste lands / SKUs | 86 / 224 / 26 | 97 / 246 / 24 |
| Via drills intersecting / tangent to SMT copper | 18 / 22 | 0 / 0 |
| All vias / drills below 0.15 mm SMT clearance | 1,031 / 48 | 545 / 0 |
| Minimum copper / SMD body edge gap, mm | 0.400 / 1.625 | 0.600 / 2.850 |
| 12 V / regulated power traces, mm | 0.60 / 0.60 | 1.60 / 1.20 |
| J1 → PS1 / PS2 series vias | 20 / 12 | 0 / 0 |
| C10.1 → J16.1, mm / vias | 41.4627 / 4 | 4.8130 / 0 |
| J25.2 → R62.1, mm / vias | 178.5875 / 18 | 3.9875 / 0 |

Lengths follow track centers and exclude barrel depth. Body gaps include F.Fab stroke width. Each BOB socket counts as two pieces and J16 counts as one. Holes, probes, plug-ins and harnesses are excluded. All **76/76** Morpho pin names and nets match R7. CN10.1/2 retain INA_SDA/SCL as unloaded contacts without J21. J2 and J23 change keying. J16 changes both socket and pin order.

- R64–R67 hold module DE low at 2.2 kΩ. R13/R16 use 2.2 kΩ on PA15/PB4. A 25 kΩ pull-up gives 0.267 V at 3.3 V or 0.294 V at 3.6 V with the pulldown at +1%. Each B5819W SL (D13–D16) feeds its own 330 Ω A bias. Fit R35–R38 upright and R39 flat.
- J2 closes E5V through R1 (470 Ω) into R2 ∥ R68 (687.5 Ω). HIGH is 2.970 V nominal and 2.798 V at 4.75 V with adverse 1% resistors. The calculated 500 pF discharge to 0.8 V falls from 1.444 to 0.451 µs. Measure full bus release separately. R47 limits initial AO3400A gate drive to about 10 mA at 3.3 V. R48 remains 1 kΩ.
- Both bucks have 22 µF / 25 V on VIN, raw output and fused output. F2/F3 use [C692149](https://www.lcsc.com/product-detail/C692149.html). At 65 mΩ and 300/460 mA, the drops are 19.5/29.9 mV. With −4% outputs this leaves 4.7805/3.1381 V **before** copper and contact losses. COMM has just 3.1 mV left above 3.135 V. Confirm loaded margins and effective MLCC capacitance.
- The SS34 has separate heat spreaders. F3 uses three parallel In1 taps at least 5 mm inside COMM. In2 is GND. The outer GND fills use thermal relief on front SMT lands. C8–C10 sit beside their modules and J24/J25 have local input protection. F1 uses the existing Stage 3 ASMD1812-200-30V selection. Its 3D body is an approximate envelope.

## J16 · BMI088V1.0 SPI

J16에는 2.54 mm 1×40 암헤더에서 잘라낸 **1×9 수직 소켓 한 개**를 실장합니다. 전원을 끈 상태에서 모듈의 IIC/SPI 스위치를 **SPI**로 설정합니다. 부품면에서 왼쪽 사각 패드 1에 VCC를 맞추고 오른쪽 끝이 INT3인지 확인합니다.

| Pin | BMI088V1.0 | Carrier net | MCU |
| ---: | --- | --- | --- |
| 1 | VCC | MCU_3V3 | 3.3 V |
| 2 | GND | GND | GND |
| 3 | MISO | IMU_MISO | PA6 |
| 4 | MOSI | IMU_MOSI | PA7 |
| 5 | SCLK | IMU_SCK | PA5 |
| 6 | CSB1 | IMU_CS_ACC | PA4 |
| 7 | CSB2 | IMU_CS_GYR | PB0 |
| 8 | INT1 | IMU_INT1_ACC | PC2 |
| 9 | INT3 | IMU_INT3_GYR | PC3 |

KiCad 좌표에서 1번 패드는 (125.00, 72.75) mm, 9번 패드는 (145.32, 72.75) mm입니다. 세워 꽂은 모듈의 예상 점유 면적은 25.5 × 5.0 mm입니다. [기구 검사 결과](kicad/fab/verification.json)에서 C10의 courtyard까지 여유는 0.355 mm, 기판 동쪽 끝까지는 2.090 mm입니다. 조립 전 [1:1 출력물](kicad/fab/check-1to1-print.pdf)과 실물의 핀 방향 및 간섭 여부를 확인합니다.

## Bring-up checklist

1. Isolate motor power and keep the independent cutoff active. Check shorts, PS1 5 V / PS2 3.3 V orientation (VIN, GND, OUT), and [JP5 pins 5–6 for E5V](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=19). Disconnect USB before applying 12 V. **J1 and J2 both accept XH-2.** Mark harnesses. J1.1 is +12 V, J1.2 GND. J2 takes only a dry contact. J23 PH-3 uses 3V3 / NC / SW. J25 PH-2 is auxiliary sensing.
2. Current-limit the supply. Use TP1/10/11 for ground. Check TP2 protected VIN, TP3 E5V, TP4 COMM and TP5 MCU. Verify ≥4.75 V at CN7.6 and ≥3.135 V at the farthest BOB under load, including start-up, brownout and rail loss.
3. Open [SB6](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=23) for PA5 IMU SCK. Select **SWD-only before PB2**. Preload PB2 and all DE outputs LOW before enabling GPIO drive. Enable the PWR clock and set `PWR_CR3.UCPD1_DBDIS = 1` before sampling dock inputs. The [STM32G474 CMSIS header](https://github.com/STMicroelectronics/cmsis-device-g4/blob/master/Include/stm32g474xx.h) names the mask `PWR_CR3_UCPD_DBDIS`.
4. Remove each BOB’s R4 and fit its external 10 kΩ RTS pulldown. Verify TP7 LOW with RUN open and HIGH closed. Scope TP8 (PB2), TP9 (NRST), TP6 (HIGH disables TX), RTS and bus release on each leg. Check reset, harness disconnect, idle bias, **Unitree A/B polarity**, and both bus terminators before enabling transmission. Verify CAN, IMU, piezo, dock and auxiliary inputs.

## Reproduce

From this directory run KiCad 10.0.6’s bundled Python with `-B` on `scripts/build_schematic.py`, `scripts/build_pcb.py`, `scripts/compare_r7.py ../nucleo-carrier-next/kicad`, `scripts/build_fab.py` and `scripts/check_a02_clearance.py kicad/nucleo-carrier-lite.kicad_pcb --all-0402` in order. All five exited 0. A02 found no 0402 targets. ERC errors/warnings were 0/0. DRC violations/unconnected/parity were 0/0/0. [Geometry checks](kicad/fab/verification.json) measured a 0.225 mm minimum drill-to-SMT gap, 1.00/0.15 mm minimum lettering height/stroke and zero ink collisions. Both logos, nine module envelopes (1.19 mm minimum gap), four washer exclusions and both SHA-256 manifests passed.
