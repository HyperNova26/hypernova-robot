<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite · Rev L1

2026-12-11 · Windows · KiCad CLI 10.0.6 · bundled Python 3.11.5

**✅ 발주 가능 (2026-12-11 R1 풀업을 E5V 5V로 수정 완료 · ERC 0/0, DRC 0/0/0, compare_r7 PASS)**
J2 RUN 닫힘 시 EXT_INTLK_RET = 2.973 V 공칭 / 2.801 V 최악(−5% 레일·±1% 저항)으로 TI SN74LVC10A VIH ≥ 2.000 V 규격을 +0.801 V 여유로 통과합니다.

## Population and pin compatibility

| Carrier assembly | Rev R7 | Rev L1 | Difference |
| --- | ---: | ---: | ---: |
| Bare-board design dimensions | 180 × 150 mm | 150 × 115 mm | −36.1% area |
| 1ch soldered pieces | 141 | 100 | −41 |
| 1ch solder joints | 518 | 363 | −155 |
| 4ch soldered pieces | 156 | 124 | −32 |
| 4ch solder joints | 563 | 426 | −137 |
| Distinct purchased carrier MPNs, either population | 72 | 40 | −32 |

Counts come from the variant BOMs, exported netlists and physical PCB pad counts. Composite BOB and BMI088 sockets count as two pieces per fitted reference. H1–H4 and TP1–TP6 require no soldered parts. Counts exclude removable modules, external BOB rework and harnesses. Including all external BUY rows, L1 has 42 distinct MPNs at 1ch and 43 at 4ch. R7 has 72 and 73 respectively. The separate R7 procurement baseline provided for this build is 48 DigiKey SKUs. For the catalog items explicitly marked BUY in the Lite BOMs, 1ch uses 40 DigiKey + 1 Samtec + 1 LCSC SKU, and 4ch uses 41 DigiKey + 1 Samtec + 1 LCSC SKU. These are catalog selections. The R7 figure has no cart here for independently reproducing its scope. The selected input fuse is Yageo SMD1812B200TF/30. [DigiKey F1 listing](https://www.digikey.com/en/products/detail/yageo/SMD1812B200TF-30/26283773)

The four-layer order target is JLC04161H-7628, 1.60 mm FR-4. Lite retains the R7 KiCad dielectric model (0.180 / 1.115 / 0.180 mm, 0.0175 mm inner copper). JLC lists 0.2104 / 1.065 / 0.2104 mm and 0.0152 mm inner copper for that order code. Use the manufacturer's stack for impedance calculations and order review. [JLC stackup table](https://jlcpcb.com/impedance)

The exported Lite and R7 netlists agree on the MCU pin names at all 76 Morpho contacts. All retained J3–J20 and J22–J25 interfaces have the same pin-to-net assignments. Removing J21 frees CN10.1 (PC9, former INA_SDA) and CN10.2 (PC8, former INA_SCL). Both contacts remain physically present and are marked NC. The LED, piezo, LiDAR, status input, ToF, IMU, CAN-FD and four UART/DE firmware assignments are preserved. CN7.6 is E5V, CN7.14 is NRST, and CN7.16 is MCU_3V3.

From the staged directory, run `scripts/compare_r7.py <R7-kicad-directory>` with KiCad Python and `-B` to repeat the comparison. All interface, electrical, and solder-land checks pass (exit code 0). Net names and quantities come from the exported files.

## Electrical release conditions

- **RUN contact (fixed to E5V).** J2-open pulls EXT_INTLK_RET to GND. J2-closed feeds the 1.5 kΩ / 2.2 kΩ divider from protected E5V (5.0 V), giving 2.973 V nominal and 2.801 V at 4.75 V with adverse ±1% resistor tolerances (passing TI SN74LVC10A VIH ≥ 2.000 V with +0.801 V margin, while D7 BZT52C4V7 clamps well within 5.5 V Ioff-tolerant limits). [TI SN74LVC10A, recommended operating conditions](https://www.ti.com/lit/ds/symlink/sn74lvc10a.pdf)
- **Cutoff time.** The complete path includes J2 harness and D7 capacitance, U1, U2 enable-to-high-impedance delay, the external 10 kΩ BOB RTS pulldown, and SP3485 driver turn-off. With the specified circuit, 500 pF at the return alone takes approximately 0.99 µs to discharge from 1.962 V to 0.8 V through 2.2 kΩ. This is an illustrative load. End-to-end timing and RUN input slew require the installed harness. Measure J2 release, U1 input, TP6, module RTS and bus release on each leg with the motor supply isolated. [SparkFun BOB-10124](https://www.sparkfun.com/sparkfun-transceiver-breakout-rs-485.html) · [TI slow-input guidance](https://www.ti.com/document-viewer/lit/html/SCEA046B/GUID-0E90A9D8-1C65-464E-B995-05F8EA13EC9F)
- **UART bias.** D13 pad 2 is COMM_3V3 and cathode pad 1 is BIAS_A. The 330 Ω ±1% pair gives 223.8 mV under the R7 comparison assumptions of COMM_3V3 = 3.135 V at the bias source, D13 Vf = 0.350 V, two 120 Ω terminators at −1%, and four parallel 12 kΩ loads. Confirm rail voltage, biased bus idle and powered-off rail leakage on hardware. A Schottky diode has finite reverse leakage. The manufacturer specifies up to 75 µA at 10 V and 25°C. [onsemi MBR0520LT1G datasheet](https://www.onsemi.com/pdf/datasheet/mbr0520lt1-d.pdf)
- **Rail faults and power-up.** F1 is a 30 V, 2 A hold PTC. D1 follows F1 and precedes the series Schottky D_REV1. The numeric suffix supports KiCad annotation. PS1 and PS2 share VIN12_PROT. F2/F3 are resettable fuses and D2/D3 are transient clamps. Lite omits the R7 rail-window supervision, startup delay and active protection. A buck-output overvoltage or falling COMM rail can reach peripherals before the PTC trips or valid logic returns. Test 5 V/3.3 V output selection, sequencing, independent rail loss and USB power configurations with current-limited supplies. The external motor-power cutoff remains independent of J2 and J25.
- **Delivered regulator voltage.** ST specifies 4.75–5.25 V at CN7.6 and JP5 pins 5–6 for E5V. The 5 V RECOM's ±5% output accuracy alone permits 4.75 V at its own output. That leaves zero allowance at the low corner for F2, connector or copper drop at positive load. Verify CN7.6 and each loaded 3.3 V module pin across supply, load and temperature for each regulator option before claiming interchangeability over the full range. [ST UM2505](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=19) · [RECOM output tolerances](https://g.recomcdn.com/media/Datasheet/pdf/.ft_PFiEZ/.tac185dad0176a7816122/Datasheet-274/R-78E-1_0.pdf#page=2)
- **Reset and population.** R34 copies the R7 470 kΩ pulldown from NRST to GND. The plugged-in Nucleo supplies the reset pullup. Eight 0805 resistor values preserve the specified functions and R7 reset behavior. Fit external BOB RTS-to-GND 10 kΩ after removing its R4. Assemble one local and one far-end terminator per bus. Fit U3's receive pullups for the single-channel population per BOM. ToF pullups are supplied by the attached modules.
- **Power-module sockets.** PS1/PS2 use the 2.54 mm, three-position Mill-Max 801-43-003-10-012000. Both specified vertical Murata and RECOM families map positive input, common and positive output to pins 1–3. The socket accepts 0.635–0.940 mm effective lead diameter. Murata round leads span approximately 0.711–0.813 mm. RECOM rectangular leads span 0.680–0.854 mm on the diagonal. Confirm contact engagement, retention and polarity on actual parts, particularly in vibration. Other 78xx-style modules need their own pin, envelope and contact checks. [Murata drawing](https://www.murata.com/-/media/webrenewal/products/power/datasheet/oki-78sr.ashx) · [RECOM drawing](https://g.recomcdn.com/media/Datasheet/pdf/.ft_PFiEZ/.tac185dad0176a7816122/Datasheet-274/R-78E-1_0.pdf) · [Mill-Max socket](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/7182/801-43-003-10-012000.pdf) · [Mill-Max rectangular lead sizing](https://www.mill-max.com/sites/default/files/external/catalog/2019-06/248-249.pdf)

If a prototype shows unexpected transmit or rail behavior, isolate motor power and remove 12 V and USB before reverting to the existing R7 carrier. No physical bring-up, installation or motor test was performed.

## CAD and fabrication checks

The implementation and verification artifacts below apply only to the files in this staged directory.


