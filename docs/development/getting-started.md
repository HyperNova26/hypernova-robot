# 개발 시작 안내

HYPER v1 시스템 SW·펌웨어는 Ubuntu 24.04, Python 3.12와 ROS 2 Jazzy 환경에서 검증합니다.
[실행·인수인계 안내](../architecture/m44-handoff.md)에서 빠른 검사와 전체 통합 시험의 준비물을 구분합니다.
문서만 수정할 때는 Git과 Markdown 편집기로 시작할 수 있습니다.

## 저장소 받기

```powershell
git clone https://github.com/HyperNova26/hypernova-robot.git
Set-Location hypernova-robot
```

## 첫 작업

1. `README.md`와 `CONTRIBUTING.md`를 읽습니다.
2. 작업할 문제를 Issue로 정의합니다.
3. `main`에서 브랜치를 따서 작업합니다.
4. Pull Request에 확인 방법과 다른 영역에 미치는 영향을 함께 적습니다.

## SW 변경을 검증할 때

HYPER 구현이 포함된 작업 브랜치에서 아래 명령을 사용합니다. 저장소 루트에서 실행합니다.

```bash
python3 -B tools/verify_sim.py
```

[계층별 코드](../architecture/m39-layer-separation.md)와 [인터페이스](../architecture/m38-hyper-contracts.md)를 기준으로 영향 범위를 정합니다.
전체 실행은 [통합 시험 준비](../architecture/m44-handoff.md#2-통합-시험-준비)를 마친 환경에서 `--full`을 추가합니다.
실기 시험의 전제는 [안전 지침](../operations/safety.md)과 [인수 조건](../architecture/firmware-system-acceptance.md)에서 별도로 확인합니다.
