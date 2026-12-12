# embed-tracker

Raspberry Pi 3B (1GB RAM) + Pi Camera V2 + PCA9685 2축 서보/레이저 터렛 기반의 **객체 추적 프레임워크 및 SSH 원격 제어 도구**입니다.

## 설계 배경 및 문제 해결 과정

1. **제한된 자원(1GB RAM)과 확장성 고민**
   - 단순 테니스공 추적 스크립트에 그치지 않도록 `입력(Source) → 검출(Detector) → 추정(Estimator) → 제어(Controller) → 구동(Actuator)` 5계층으로 구조를 나누어, 타겟이나 알고리즘을 설정만으로 교체하고 전후 성능을 비교할 수 있게 설계했습니다.
   - 네트워크 왕복 지연을 줄이기 위해 추적 루프는 Raspberry Pi 온보드에서 직접 실행하고, PC는 SSH 원격 제어와 필요 시에만 켜는 루프백 프리뷰(`--preview`)를 담당하도록 분리했습니다.
2. **단계적 형상관리와 AI 협업 방식**
   - AI가 생성한 코드에 그대로 의존하지 않고, **단순 기준선(Baseline) 구현 및 측정 → 병목/떨림 개선을 커밋 단위로 검증**하는 원칙으로 개발을 진행했습니다.
   - 구현 과정에서 AI와 함께 직전 위치 주변 우선 탐색(ROI), 최신 프레임 우선 처리, 미세 진동 억제(노이즈 필터 · 데드밴드 · 스텝 제한)를 단계적으로 적용해 검출 지연과 서보 떨림을 낮췄습니다.
3. **실기 하드웨어 통합 중 직접 해결한 문제들**
   - **전원·채널·기구 트러블슈팅**: 보조 전원(MB102)과 RPi 5V 비교 테스트로 전류 부족 원인을 찾고, 채널 교차 테스트로 `ch0` 핀 접촉 불량을 분리해 `ch2`로 변경했으며, 플라스틱 피벗 유격 가공으로 상하 회전 마찰을 해소했습니다.
   - **카메라·좌표 오차 개선**: 거꾸로 장착된 카메라 영상 180° 보정, 물리 한계를 반영한 상대 영점(`Pan ±40°`, `Tilt 0°~+40°`) 설정, 화면 내 9점 범위 지정 시 모서리 점 탈락으로 생기던 15~20cm 오차를 전체 9점 피팅과 시연 거리 평면 보정으로 줄였습니다.
   - **동시성 버그 해결**: 웹 UI 9점 자동 스캔 시 화면이 멈추던 원인을 `threading.Lock` 재진입 데드락으로 진단해 `RLock`으로 수정했습니다.

---

## 아키텍처 (5계층 플러그인 파이프라인)

```text
[FrameSource] ─▶ [TargetDetector] ─▶ [StateEstimator] ─▶ [TurretController] ─▶ [TurretActuator]
```

- `FrameSource`: `picamera2` (최신 프레임 우선 지원), `video_file`, `synthetic`
- `TargetDetector`: `tennis_ball` (동적 ROI 우선 탐색 + 전체 프레임 폴백), `color_blob` (교체 데모)
- `StateEstimator`: `passthrough`, `ema`, `kalman`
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
PYTHONPATH=src python3 -m embed_tracker.ssh_remote.cli servo set 95 105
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
