# embed-tracker

Raspberry Pi 3B (1GB RAM) + Pi Camera V2 + PCA9685 2축 서보/레이저 터렛용 경량 객체 추적 프레임워크 및 SSH 원격 제어 도구입니다.

## 아키텍처 (5계층 플러그인 파이프라인)

```text
[FrameSource] ─▶ [TargetDetector] ─▶ [StateEstimator] ─▶ [TurretController] ─▶ [TurretActuator]
```

- `FrameSource`: `picamera2` (Drop-Oldest 슬롯=1 지원), `video_file`, `synthetic`
- `TargetDetector`: `tennis_ball` (동적 ROI 우선 탐색 + 전체 프레임 폴백), `color_blob` (교체 데모)
- `StateEstimator`: `passthrough`, `ema`, `kalman` (2D 등속 칼만 필터 + 지연 선행 예측)
- `TurretController`: `direct_homography`, `profiled_homography` (데드밴드 · 히스테리시스 · 스텝 제한)
- `TurretActuator`: `pca9685_laser` (I2C `0x40` + BCM `GPIO 12` 무장 인터록), `mock`

## 로컬 테스트 환경 설정

```bash
uv venv .venv
uv pip install --python .venv/bin/python pytest numpy opencv-python-headless
.venv/bin/pytest -v
```

## `lan-pi` SSH 배포 및 제어 (`embed-tracker`)

```bash
# 1. 코드 동기화 (로컬 -> lan-pi:~/embed-tracker)
PYTHONPATH=src python3 -m embed_tracker.ssh_remote.cli deploy

# 2. 서보 단독 조작
PYTHONPATH=src python3 -m embed_tracker.ssh_remote.cli servo center
PYTHONPATH=src python3 -m embed_tracker.ssh_remote.cli servo set 95 85
PYTHONPATH=src python3 -m embed_tracker.ssh_remote.cli servo sweep
PYTHONPATH=src python3 -m embed_tracker.ssh_remote.cli servo release

# 3. 최적화 파이프라인 실행 (및 메트릭 회수)
PYTHONPATH=src python3 -m embed_tracker.ssh_remote.cli track --config configs/optimized.json --duration 10 --out results/pi_opt.jsonl

# 4. 온디맨드 프리뷰 확인 (별도 터미널에서 SSH 터널 후 브라우저 http://127.0.0.1:8088 접속)
ssh -N -L 8088:127.0.0.1:8088 lan-pi
PYTHONPATH=src python3 -m embed_tracker.ssh_remote.cli track --config configs/optimized.json --preview

# 5. 기준선 vs 최적화 비교 리포트
PYTHONPATH=src .venv/bin/python scripts/run_local_benchmark.py
PYTHONPATH=src python3 -m embed_tracker.ssh_remote.cli bench results/bench_m1.jsonl --compare results/bench_m3.jsonl
```

## Python API로 지속 SSH 세션 제어

```python
from embed_tracker.ssh_remote.client import RemoteServoSession

with RemoteServoSession(host="lan-pi") as s:
    s.center()
    s.set_angles(100.0, 95.0)
    s.set_laser(armed=True, on=True)
```

## 형상관리 · 실기 브링업 문서
- 설계 명세서: [2026-12-11-embed-tracker-design.md](docs/superpowers/specs/2026-12-11-embed-tracker-design.md)
- 구현 계획서: [2026-12-11-embed-tracker.md](docs/superpowers/plans/2026-12-11-embed-tracker.md)
- 실기 브링업 · 오차 개선 로그: [2026-12-12-hardware-bringup-and-calibration-log.md](docs/experiments/2026-12-12-hardware-bringup-and-calibration-log.md)
- 단일 파일 웹 UI 통합본: [scripts/tracker_standalone.py](scripts/tracker_standalone.py)
