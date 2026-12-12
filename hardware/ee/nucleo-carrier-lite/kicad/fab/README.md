<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# HyperNova Nucleo Carrier Lite Rev L2 제조 자료

KiCad 10.0.6에서 생성한 150 × 115 mm, 두께 1.60 mm의 4층 FR-4 기판입니다.
발주 승인 상태는 [STATUS.md](../../STATUS.md)에서 확인합니다.

| 파일 | 용도 |
| --- | --- |
| `nucleo-carrier-lite-gerber-drill.zip` | Gerber 11개, Job 1개, PTH 및 NPTH 드릴 2개와 드릴맵 2개입니다. |
| `check-1to1-print.pdf` | 실제 크기(100%)로 출력합니다. Morpho 소켓 중심 간격 60.96 mm로 인쇄 배율을 확인합니다. |
| `render-top.png`, `render-bottom.png`, `render-iso.png` | 2000 × 1600 px 출력입니다. 모듈 외곽은 소켓 좌표를 기준으로 별도로 검증했습니다. |
| `verification.json` | 기판 형상, 이격 거리, 실크 및 배선 검사 결과입니다. |
| `SHA256SUMS.txt` | ZIP, PDF, PNG, 이 문서, 원본 PCB 및 회로도, ERC·DRC 보고서의 SHA-256입니다. |

JLCONE의 4층 표준 JLC04161H-7628 적층을 선택합니다. 외층은 F.Cu/B.Cu이고 In1.Cu는
분할 전원층, In2.Cu는 GND층입니다. R7과 같은 CAD 유전체 중심 두께는 0.180/1.115/0.180 mm이고
내층 동박은 0.0175 mm입니다. 제조사 공개값은 각각 0.2104/1.065/0.2104 mm와 0.0152 mm입니다.
발주 시 적층 코드로 지정합니다. 제어 임피던스의 실측 결과는 없습니다. [JLCPCB 적층 표](https://jlcpcb.com/impedance)

ZIP 최상위에 드릴 원본과 Gerber를 모두 포함합니다.
드릴맵은 참고 도면입니다. 가공 드릴은 각각의 `.drl` 파일입니다.

KiCad 전체 심각도 ERC는 오류·경고 0건, DRC는 위반·미연결·회로도 불일치 각각 0건입니다.
3D 그림은 소켓 실장 상태를 보여주며 탈착식 모듈은 별도로 확인합니다. F1은 공칭 외형을 사용한 단순 모델입니다.
9개 플러그인 모듈의 최소 도면 간격은 1.190 mm이며 해당 쌍은 Nucleo / J3입니다.
양면 로고의 실제 Gerber 잉크 경계 및 4개 M3 와셔 구역을 PCB 기하로 확인했습니다.
드릴과 SMD 패드 사이의 최소 간격은 0.225 mm입니다.
동박 및 SMD 본체의 기판 가장자리 최소 간격은 각각 0.600 mm,
2.850 mm입니다. 실장용 좌하단 원점 파일은 [Stage 3](pcba-stage3/pcba_stage3_audit.md)를 참조하세요.
수령한 기판과 실장품의 대조, 전원 및 차단 시간 측정 결과는 STATUS.md에서 확인합니다.
