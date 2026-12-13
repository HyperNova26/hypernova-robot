<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite Rev L3 제조 자료

2026-12-13 · KiCad 10.0.6에서 생성한 127 × 105 mm, 두께 1.60 mm의 4층 FR-4 기판입니다.
발주 전에 [STATUS.md](../../STATUS.md)와 [Stage 3 검사 결과](pcba-stage3/pcba_stage3_audit.md)에서 부품 방향 대조 범위와 실측 항목을 확인합니다.

| 파일 | 용도 |
| --- | --- |
| `nucleo-carrier-lite-gerber-drill.zip` | Gerber 11개, Job 1개, PTH 및 NPTH 드릴 2개와 드릴맵 2개입니다. |
| `check-1to1-print.pdf` | 실제 크기(100%)로 출력합니다. Morpho 소켓 중심 간격 60.96 mm로 인쇄 배율을 확인합니다. |
| `render-top.png`, `render-bottom.png`, `render-iso.png` | 2000 × 1600 px 출력입니다. 모듈 외곽은 소켓 좌표를 기준으로 별도로 검증했습니다. |
| `verification.json` | 기판 형상, 이격 거리, 실크 및 배선 검사 결과입니다. |
| `SHA256SUMS.txt` | ZIP, PDF, PNG, 이 문서, 원본 PCB 및 회로도, ERC·DRC 보고서의 SHA-256입니다. |

JLCONE의 4층 표준 JLC04161H-7628 적층과 녹색 솔더 마스크를 선택합니다. 외층은 F.Cu/B.Cu이고 In1.Cu는
분할 전원층, In2.Cu는 GND층입니다. R7과 같은 CAD 유전체 중심 두께는 0.180/1.115/0.180 mm이고
내층 동박은 0.0175 mm입니다. 제조사 공개값은 각각 0.2104/1.065/0.2104 mm와 0.0152 mm입니다.
발주 시 적층 코드로 지정합니다. 제어 임피던스의 실측 결과는 없습니다. [JLCPCB 적층 표](https://jlcpcb.com/impedance)

ZIP 최상위에 드릴 원본과 Gerber를 모두 포함합니다.
드릴맵은 참고 도면입니다. 가공 드릴은 각각의 `.drl` 파일입니다.

KiCad 전체 심각도 ERC는 오류·경고 0건, DRC는 위반·미연결·회로도 불일치 각각 0건입니다.
3D 그림은 소켓 실장 상태를 보여주며 탈착식 모듈은 별도로 확인합니다. F1은 공칭 외형을 사용한 단순 모델입니다.
5개 플러그인 모듈의 최소 도면 간격은 1.750 mm이며 해당 쌍은 Nucleo / BMI088입니다.
양면 로고의 Gerber 잉크 경계와 4개 M3 와셔 구역(Ø8.0 mm)을 확인했습니다.
H2에서 J7의 2번 핀 중심에 가정한 11 × 11 mm 결합 외형까지 2.250 mm입니다.
H3에서 J15와 J23의 F.Fab 외곽까지 각각 2.183 mm와 2.000 mm입니다.
J16의 26 × 5 mm 모듈과 동쪽 2 mm 스위치를 포함한 외곽에서 J19의 F.Fab 본체까지 3.090 mm입니다.
PS1과 Nucleo 사이는 2.666 mm입니다. [Murata OKI-78SR](https://www.murata.com/-/media/webrenewal/products/power/datasheet/oki-78sr.ashx?cvid=20200224052008000000&la=en-us#page=15) 수직형의 KiCad 10 F.Fab 외곽(10.414 × 8.636 mm)을 적용했습니다.
결합 플러그와 대체 모듈의 실물 치수 및 공차는 별도 확인이 필요합니다.
상단 로고는 Nucleo를 장착하기 전에 확인합니다.
J7–J10의 F.Fab 하우징 사이 최소 간격은 10.000 mm입니다.
배선, 비아, 커넥터 본체의 기판 가장자리 최소 간격은 각각 3.150 mm,
3.200 mm, 3.050 mm입니다.
드릴과 SMD 패드 사이의 최소 간격은 0.300 mm입니다.
동박 및 SMD 본체의 기판 가장자리 최소 간격은 각각 0.600 mm,
3.050 mm입니다. 실장용 좌하단 원점 파일은 [Stage 3](pcba-stage3/pcba_stage3_audit.md)를 참조하세요.
수령한 기판과 실장품의 대조, 전원 및 차단 시간 측정 결과는 STATUS.md에서 확인합니다.
