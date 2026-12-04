<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# KiCad 10.0.6 풋프린트 치수 검증 기록

- **작성일**: 2026-12-04 (Round 3A)
- **KiCad 검증 버전**: `10.0.6` (`CarrierNext.pretty` 커스텀 3/3 파싱 통과, `footprint-manifest.json` 내장 28/28 존재 확인)

| 대상 | 확인된 치수 및 핀 기준 | 출처 · 상태 |
| :--- | :--- | :--- |
| **SparkFun `BOB-10124`** *(RS-485, SP3485)* | 외곽 **22.86 × 27.94 mm** *(제품 페이지 반올림 표기와 차이 있음)*. 부품면 기준 `JP9.1` 원점(`+X` 우, `+Y` 하): `JP9.1–5` = `X=0, Y=0 / 2.54 / 5.08 / 7.62 / 10.16 mm` (`VCC / DI / RO / RTS / GND`), `JP3.1–3` = `X=19.05, Y=7.62 / 5.08 / 2.54 mm` (`GND / A / B`). 총 8패드. | [SparkFun EAGLE 원본 `.brd`](https://raw.githubusercontent.com/sparkfun/RS-485_Breakout/master/Hardware/RS485_Breakout.brd) · **CAD 검증 완료** *(발주 전 실물 1:1 종이 출력 대조 권장)* |
| **`NUCLEO-G474RE` (`MB1367`)** | `CN7`–`CN10` **소켓 중심 간격 60.96 mm** (`2.400 in`), 안쪽 열 간격 **58.42 mm**, 바깥쪽 열 간격 **63.50 mm**. 각 2×19 2.54 mm 수직 암소켓. | KiCad 10 내장 Morpho 템플릿 좌표 차 + [ST UM2505 그림 6](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=11) · **검증 완료** |
| **DeviceMart `FA249`** *(SOIC-8→DIP-8, 보유 2개)* | 외곽 **23 × 10 mm**, 헤더 **2열 × 4핀**, 열 내 피치 **2.54 mm**. **두 열 사이 정확한 중심 간격은 판매처 도면에 미기재.** → 일체형 7.62 mm DIP-8 소켓 대신 **독립 `1×4` 암소켓 2개**(`PinSocket_1x04_P2.54mm_Vertical`) 배정 *(임시 배치 간격 7.62 mm, 발주 전 보유품 실측 필수!)*. | [DeviceMart FA249](https://www.devicemart.co.kr/goods/view?no=24195) · **`[실물측정필요]`** |
| **Bosch `BST00767`** *(`BMI088` 셔틀보드)* | 외곽 **22 × 14 mm**, `P1` 7핀 + `P2` 9핀, 피치 **1.27 mm**, 열 중심 간격 **17.78 mm** (`0.700 in`). `P1.1=(0,0)`(패드 1), `P2.1=(17.78,0)`(패드 8). 부품면 기준 센서 `+X` 위, `+Y` 왼쪽, `+Z` 관찰자 방향. 총 16패드. | [Bosch 셔틀 도면·핀표](https://www.bosch-sensortec.com/media/boschsensortec/downloads/shuttle_board_flyer/application_board_3_1/bst-bmi088-sf000.pdf) · **검증 완료** |
| **0402 연습 쿠폰 (`A04`)** | `PracticeCoupon_0402_HandSolder`: 20 × 12 mm, 24패드 (`1.50 / 2.00 / 2.50 mm` 간격 랜드). `board_only`, `exclude_from_bom`, `exclude_from_pos_files` 적용. | 커스텀 (`CarrierNext.pretty`) · **파싱 검증 완료** |
