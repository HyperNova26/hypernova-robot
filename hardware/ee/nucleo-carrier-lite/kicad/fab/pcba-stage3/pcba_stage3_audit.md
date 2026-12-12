# HyperNova Nucleo Carrier Lite · Rev L2 · Stage 3

Use the Stage 3 Gerber/drill ZIP, BOM and CPL in this directory together.
The four-channel build has 97 Top SMD placements, 246 paste lands and
24 order codes. The PCB is 150 × 115 × 1.60 mm, JLC04161H-7628.
The CPL and plot origin are both at the lower left. See [bring-up](../../../STATUS.md).

Check the assembly preview before ordering. The CPL applies the existing Stage 3
SOIC +270° and SOT-23 +180° offsets to actual board rotations. J22 faces west,
with its +0.250 mm X placement correction. Pin 1 of D_REV1 and D13–D16 is the
right-hand cathode. D2, D3 and D7 have left-hand cathodes. Check the different
orientations of D8 and D9–D12. Verify C692149, stock and assembly fees in the quote.

Fit through-hole parts separately. Use XH-2 for J2, PH-3 for J23 (center empty)
and PH-2 for J25. Mount the 120 Ω resistors R35–R38 upright, R39 flat.

2026-12-13 · YEONHO SMW250용 J1, J2, J7–J10, J15, J24의 PTH 24개를 Ø1.05 mm로,
PS1·PS2 소켓의 PTH 6개를 Ø0.90 mm로 확대했습니다.

Fit a 2.54 mm 1×9 vertical female socket at J16 for the upright BMI088V1.0.
Set the module switch to SPI. Match VCC to square pad 1 (3.3 V, west),
GND to pad 2 and INT3 to pad 9 (east).
