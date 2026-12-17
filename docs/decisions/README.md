# 결정 기록 (ADR)

되돌리기 어렵거나 여러 영역에 영향을 주는 결정을 짧게 남깁니다. 상태는 `Proposed`, `Accepted`, `Superseded` 셋만 씁니다.

파일명은 `NNNN-short-title.md`. 안에는 이만큼 담습니다.

1. 상태와 날짜
2. 배경과 문제
3. 검토한 선택지
4. 결정과 그 결과
5. 다시 볼 조건

## 목록

- [ADR-0001: 단일 저장소로 시작](./0001-monorepo-first.md) — Accepted
- [ADR-0002: 공통 개발 환경](./0002-dev-environment.md) — Proposed
- [ADR-0003: PAIR360 데모 지형의 시뮬레이터 world 프레임](./0003-pair360-demo-frame.md) — Superseded (ADR-0006)
- [ADR-0004: 로봇 상태 토픽과 상태 코드](./0004-locomotion-status-topic.md) — Proposed
- [ADR-0005: Policy IO schema 2 (LiDAR 기억 height map)](./0005-policy-io-schema-2.md) — Proposed
- [ADR-0006: PAIR360 mesh_v3 지형은 pair360_map 좌표를 변환 없이 쓴다](./0006-pair360-map-frame.md) — Proposed
- [ADR-0007: SW·AICV 인터페이스를 hn_interfaces 하나에 두고, 토픽 접두어로 팀을 나눈다](./0007-merge-sw-interfaces.md) — Proposed
