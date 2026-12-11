# Embed-Tracker 설계 명세서

- **작성일**: 2026-12-11
- **대상 경로**: `~/projects/embed-tracker` (로컬 개발 · 형상관리) → `lan-pi:~/embed-tracker` (SSH 동기화 · 실행)
- **목적**: 임베디드시스템설계 과목 프로젝트 — Raspberry Pi 3 Model B (1GB RAM) 환경에서 Pi Camera V2로 테니스공을 빠르고 정확하게 인식해 2축 서보 + 레이저 터렛으로 흔들림 없이 조준하는 **확장 가능한 객체 추적 프레임워크** 구축

---

## 1. 핵심 목표와 성공 기준

1. **프레임워크 아키텍처**: 입력(`FrameSource`) → 객체 검출(`TargetDetector`) → 상태 추정(`StateEstimator`) → 좌표 변환·제어(`TurretController`) → 하드웨어 출력(`TurretActuator`)을 추상 인터페이스로 분리하여, 설정이나 플러그인 교체만으로 타겟·알고리즘·장치를 바꿀 수 있어야 한다.
2. **1GB RAM 환경에서의 속도·정확도·안정성**:
   - Raspberry Pi 3B(ARMv7, 1GB RAM) 온보드에서 프레임 적체 없는 저지연 추적과 안정적 메모리 점유(RSS)를 유지한다.
   - SG90/SG90S 서보의 잔떨림(jitter)과 오버슈트를 억제하면서 빠른 목표 추종을 달성한다.
3. **SSH 원격 제어 및 계측**:
   - 로컬 PC에서 `ssh lan-pi`를 통해 서보 단독 제어, 캘리브레이션, 추적 실행, 온디맨드 카메라 프리뷰, 벤치마크 회수를 수행한다.
4. **단계적 형상관리(Git History)**:
   - 단순 기준선(Baseline) 구현과 기준 성능 측정을 먼저 커밋한 뒤, 비전 고속화·흔들림 억제·정밀 캘리브레이션 개선을 의미 있는 커밋 단위로 누적하여 각 최적화의 효과를 수치로 입증한다.

---

## 2. 하드웨어 및 시스템 환경

| 항목 | 사양 / 설정 기준 |
|---|---|
| 타겟 보드 | `lan-pi` (`192.168.137.50`, user `rpi`, Raspberry Pi 3 Model B Rev 1.2, 1GB RAM) |
| 런타임 | `/usr/bin/python3` (`cv2`, `picamera2`, `lgpio`, `smbus2` 설치 확인됨) |
| 물리 배치 | 고정 Pi Camera V2 + 2축 서보(Pan/Tilt) 레이저 터렛 |
| 서보 드라이버 | PCA9685 (I2C 버스 `1`, 주소 `0x40`, `50Hz`, 펄스 폭 `500~2400us`) |
| 서보 채널·범위 | Pan: 채널 `1` (`60.0° ~ 120.0°`, 기본 `90.0°`), Tilt: 채널 `0` (`60.0° ~ 120.0°`, 기본 `90.0°`) |
| 레이저 | 3핀 모듈, BCM `GPIO 12`, `active_high=true`, `lgpio` 제어 |
| 로컬 개발 PC | `~/projects/embed-tracker`, 키 기반 `ssh lan-pi` 연결 |

---

## 3. 프레임워크 아키텍처 및 데이터 모델

### 3.1 표준 데이터 타입 (`embed_tracker/core/types.py`)

- `FramePacket`: `frame_id: int`, `timestamp_ns: int`, `image: np.ndarray` (`BGR uint8`, shape `H x W x 3`), `width: int`, `height: int`
- `Detection`: `u: float` (정규화 X `0..1`), `v: float` (정규화 Y `0..1`), `radius_px: float`, `confidence: float`, `bbox: tuple[int, int, int, int]`
- `TargetState`: `u: float`, `v: float`, `vu: float`, `vv: float` (정규화 좌표 속도), `visible: bool`, `confidence: float`, `timestamp_ns: int`
- `TurretPose`: `pan_deg: float`, `tilt_deg: float`, `laser_on: bool`
- `TurretCommand`: `pan_deg: float`, `tilt_deg: float`, `laser_on: bool`, `reason: str`
- `CycleMetrics`: `frame_id: int`, `capture_ms: float`, `detect_ms: float`, `control_ms: float`, `e2e_ms: float`, `rss_mb: float`, `target_u: float | None`, `target_v: float | None`, `pan_deg: float`, `tilt_deg: float`, `servo_delta_deg: float`

### 3.2 5계층 추상 인터페이스 (`embed_tracker/core/interfaces.py`)

1. **`FrameSource`**
   - `start() -> None`, `read(timeout_s: float) -> FramePacket | None`, `stop() -> None`
   - 구현체:
     - `PiCamera2Source`: Pi Camera V2 `lores`(`640x480`) 스트림 캡처. 최적화 단계에서 백그라운드 스레드 + 크기 1 Drop-Oldest 슬롯으로 전환.
     - `VideoFileSource` / `SyntheticSource`: 로컬 PC 테스트 및 리플레이 벤치마크용.
2. **`TargetDetector`**
   - `detect(frame: FramePacket, roi_hint: tuple[int, int, int, int] | None = None) -> Detection | None`
   - 구현체:
     - `TennisBallDetector`: 형광 노랑-연두 HSV 범위 + 모폴로지 + 원형도(`4πA/P²`)·반지름 필터 기반 테니스공 검출. 최적화 단계에서 `roi_hint` 우선 크롭 탐색(미검출 시 전체 프레임 폴백) 지원.
     - `ColorBlobDetector`: 설정 파일의 HSV 임계값만 바꿔 임의 색상 타겟을 추적하는 플러그인 교체 데모용.
3. **`StateEstimator`**
   - `reset() -> None`, `update(detection: Detection | None, timestamp_ns: int) -> TargetState`
   - 구현체:
     - `PassThroughEstimator`: 필터링 없이 검출 좌표를 그대로 전달(Baseline 대조군).
     - `EmaEstimator`: 지수이동평균 평활화(벤치마크 비교용).
     - `KalmanEstimator`: 2D 등속 모델(`[u, v, vu, vv]`) 칼만 필터. 측정 노이즈 제거 및 `lead_time_s`만큼 미래 위치 선행 예측.
4. **`TurretController`**
   - `compute(state: TargetState, current_pose: TurretPose, dt: float) -> TurretCommand`
   - 구현체:
     - `DirectHomographyController`: 정규화 좌표 `(u, v)`를 Homography 행렬로 `(pan, tilt)`로 즉시 변환(Baseline 대조군).
     - `ProfiledHomographyController`: Homography 변환 결과에 **데드밴드(`deadband_deg`)**, **히스테리시스**, **오차 비례 감속/가속도 클램핑(`max_step_deg`, `max_accel_deg_s2`)**을 적용하여 SG90 서보의 떨림과 오버슈트 억제.
5. **`TurretActuator`**
   - `initialize() -> None`, `apply(cmd: TurretCommand) -> TurretPose`, `set_armed(armed: bool) -> None`, `release() -> None`, `emergency_stop() -> None`
   - 구현체:
     - `PCA9685LaserActuator`: `smbus2` 직접 레지스터 제어(`MODE1`, `PRESCALE`, `LEDn_ON/OFF`) + `lgpio` 레이저 무장 인터록.
     - `MockActuator`: PC 단위·통합 테스트 및 명령 궤적 검증용.

### 3.3 조립 계층 (`ComponentRegistry` & `PipelineRunner`)

- `ComponentRegistry`: 이름-클래스 매핑(`"tennis_ball": TennisBallDetector`, `"kalman": KalmanEstimator` 등)을 관리하며 외부 플러그인 등록(`register_*`) API를 제공한다.
- `PipelineRunner`: 설정 파일(`config.json`/`yaml`)을 읽어 5개 컴포넌트를 조립하고, 제어 주기(`control_hz`) 루프를 실행하며 `CycleMetrics`를 JSONL로 기록한다.

---

## 4. SSH 원격 제어 및 온디맨드 프리뷰 설계 (`embed_tracker/ssh_remote/`)

1. **로컬 PC CLI (`embed-tracker`)**
   - `deploy`: 로컬 `embed_tracker` 패키지와 설정 파일을 `rsync`로 `lan-pi:~/embed-tracker`에 동기화.
   - `servo set <pan> <tilt>` / `servo move <pan> <tilt> --duration 0.5` / `servo center` / `servo sweep` / `servo release` / `servo status`: SSH로 `lan-pi`의 온보드 서보 CLI 호출.
   - `calibrate`: 캘리브레이션 포인트 수집 및 Homography 행렬 검증·저장.
   - `track [--config ...] [--armed] [--preview] [--duration ...]`: `lan-pi`에서 추적 파이프라인을 실행하고 종료 시 메트릭 JSONL을 로컬 `results/`로 회수.
   - `bench --compare <run_a> <run_b>`: 마일스톤별 JSONL 로그를 읽어 FPS, E2E 지연(p50/p95), RSS 메모리(MB), 정지 타겟 서보 표준편차(jitter) 비교표 출력.
2. **Python 원격 제어 세션 (`RemoteServoSession`)**
   - 외부 Python 스크립트에서 반복적으로 서보를 제어할 때 매번 SSH 프로세스를 새로 띄우지 않도록, `ssh -T lan-pi` 1회 연결 뒤 `stdin`/`stdout` JSON-line 프로토콜(`{"cmd": "set", "pan": 90.0, "tilt": 90.0}\n`)로 저지연 제어한다.
3. **온디맨드 카메라 프리뷰 (`--preview`)**
   - 기본 추적 및 벤치마크 시에는 완전히 비활성화하여 Pi 3B의 CPU와 1GB RAM을 100% 인식·제어에 사용한다.
   - `--preview` 지정 시에만 `lan-pi` 내부 `127.0.0.1:8088`에 경량 MJPEG HTTP 엔드포인트(검출 원, ROI 박스, 예측 위치, 목표 각도 오버레이)를 띄우고, 로컬 PC에서 `ssh -L 8088:127.0.0.1:8088 lan-pi` 터널을 열어 브라우저로 확인한다.

---

## 5. 하드웨어 안전 및 에러 처리

1. **이중 각도 제한**: `TurretController`와 `PCA9685LaserActuator` 양쪽 모두에서 설정된 `pan_min~pan_max`, `tilt_min~tilt_max` 범위로 하드 클램핑한다.
2. **레이저 무장 인터록**: `armed` 기본값은 `False`이며, 명시적 `--armed` 또는 `set_armed(True)` 없이 레이저가 켜지지 않는다.
3. **타겟 유실 Fail-safe**: 타겟 미검출이 `lost_timeout_s` 이상 지속되면 `laser_on=False`를 출력하고 마지막 안전 각도를 유지한다.
4. **종료 보장**: `SIGINT`, `SIGTERM`, 처리되지 않은 예외, SSH 원격 파이프(`EOF`/BrokenPipe) 종료 시 `try...finally` 블록에서 즉시 레이저 강제 OFF(`force_off`) 및 서보 PWM OFF(`release`)를 실행한다.
5. **하드웨어 초기화 실패**: I2C 장치(`0x40`) 미응답 또는 카메라 점유 충돌 시 명확한 오류 메시지와 non-zero 종료 코드를 반환하고 리소스를 정리한다.

---

## 6. 형상관리 마일스톤 (Git 커밋 계획)

각 마일스톤은 독립적으로 실행·측정 가능한 단위로 구성하며, 동일 테스트 시나리오의 측정 결과를 함께 기록한다.

1. **Milestone 1 — Baseline 프레임워크 & SSH 서보 제어**
   - 5계층 인터페이스, `ComponentRegistry`, `PipelineRunner`, `PCA9685LaserActuator`, `PiCamera2Source`(동기 읽기), `TennisBallDetector`(전체 화면 탐색), `PassThroughEstimator`, `DirectHomographyController`, 로컬 `ssh_remote` 서보 CLI 및 단위 테스트 구축.
   - Baseline 성능(FPS, 지연시간, RSS 메모리, 정지 타겟 서보 떨림) 측정.
2. **Milestone 2 — 1GB RAM · 비전 고속화**
   - `PiCamera2Source` 백그라운드 Drop-Oldest 슬롯(크기 1) 적용.
   - `TennisBallDetector`에 직전 위치 기반 동적 ROI 탐색 및 폴백, 사전 할당/최소 복사 연산 적용.
   - Baseline 대비 FPS·지연·RSS 변화 측정.
3. **Milestone 3 — 서보 흔들림 억제 · 예측 정밀 제어**
   - `KalmanEstimator` 구현(노이즈 제거 + 지연 선행 예측).
   - `ProfiledHomographyController` 구현(데드밴드 + 히스테리시스 + 속도/가속도 제한 프로파일).
   - 정지 및 이동 타겟에서의 서보 떨림(std dev)과 조준 오차 변화 측정.
4. **Milestone 4 — 캘리브레이션 · 온디맨드 프리뷰 · 플러그인 확장성 입증**
   - 캘리브레이션 워크플로우 및 `--preview` SSH MJPEG 오버레이 추가.
   - `ColorBlobDetector` 및 `EmaEstimator` 플러그인 교체 예제, `bench --compare` 리포트 생성기 완성.

---

## 7. 테스트 및 검증 전략

1. **로컬 PC 자동 테스트 (`pytest`, 하드웨어 불필요)**
   - `SyntheticSource` + `MockActuator`를 사용한 end-to-end 파이프라인 테스트.
   - `TennisBallDetector`: 합성 프레임 내 노랑-연두 원 검출, 다중 방해물 필터링, ROI 추적 및 타겟 이탈 시 전체 프레임 폴백 검증.
   - `KalmanEstimator`: 가우시안 노이즈가 섞인 궤적 입력 시 위치 분산 감소 및 등속 이동 선행 예측 정확도 검증.
   - `ProfiledHomographyController`: 각도 범위 클램핑, 데드밴드 내 불필요 이동 차단, 스텝 크기 제한 검증.
   - `RemoteServoSession` / SSH CLI: JSON-line 직렬화·파싱 및 SSH 명령 인자 조립 단위 테스트(Mock subprocess).
2. **`lan-pi` 실기 검증**
   - 서보 단독 테스트(`servo center`, `servo sweep`, `servo release`)로 기계적 간섭·방향 확인.
   - 4점 이상 Homography 캘리브레이션 후 화면 사분면·중앙 레이저 조준 오차 확인.
   - M1 → M2 → M3 → M4 각 단계별 벤치마크 로그를 회수해 비교표 작성.
