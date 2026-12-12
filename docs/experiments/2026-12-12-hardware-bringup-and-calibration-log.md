# 하드웨어 브링업 · 오차 분석 · 형상관리 기록 (2026-12-11 ~ 2026-12-12)

이 문서는 Raspberry Pi 3 Model B (1GB RAM) 기반 객체 추적 시스템을 설계하고 실기 하드웨어에 통합하면서 발생한 **전원·기구·광학·소프트웨어 문제를 원인 격리부터 수정·검증까지 단계별로 기록한 형상관리 로그**입니다.

![조립 하드웨어 구성](../assets/tracker.jpg)

---

## 1. 아키텍처 및 소프트웨어 마일스톤 (Git 이력)

| 단계 | 주요 커밋 | 구현 내용 및 검증 포인트 |
|---|---|---|
| 설계 · 계획 | `5b1ed20`, `61aaf67` | 5계층 프레임워크(`Source → Detector → Estimator → Controller → Actuator`) 명세 및 14개 태스크 계획 수립 |
| **M1** Baseline | `7bd829c` ~ `b65f56f` | 표준 인터페이스, `PCA9685LaserActuator`, `PiCamera2Source`(동기), 전체화면 `TennisBallDetector`, `DirectHomographyController`, SSH 원격 CLI/세션, JSONL 벤치마크 리포터 |
| **M2** 1GB RAM · 속도 | `eae8c4b`, `56fed1d` | `drop_oldest=True` 크기 1 캡처 슬롯 + 클램프된 동적 ROI 우선 탐색(미검출 시 전체 프레임 폴백) |
| **M3** 흔들림 · 정밀 제어 | `1eb6433`, `9eb8886` | 2D 등속 `KalmanEstimator`(지연 선행 예측·단기 코스팅) + `ProfiledHomographyController`(히스테리시스 데드밴드·스텝/가속도 제한) |
| **M4** 프리뷰 · 플러그인 | `4e4495b`, `0f2f248`, `3ab6560` | `127.0.0.1:8088` 온디맨드 MJPEG 프리뷰(`ssh -L`), `ColorBlobDetector`·`EmaEstimator` 플러그인 교체 데모, 설정 병합 버그 수정 |
| 리뷰 하드닝 | `43e8146` | CLI/세션 범위 외 입력 차단, `SIGTERM`/`BrokenPipeError` 시 레이저 OFF·PWM 해제 보장, `PCA9685` 부분 초기화 예외 마스킹 방지, 캡처 시간 포함 주기 페이싱 수정, 대각 공선·중복·NaN 캘리브레이션 차단 |

---

## 2. 실기 하드웨어 브링업 & 오차 개선 로그

### H/W-1. MB102 브레드보드 전원 분리 vs RPi 5V 직결 및 레이저 5V 전환
- **현상**: PCA9685 I2C 레지스터(`MODE1=0x20`, `MODE2=0x04`, `PRESCALE=0x79`)는 정상 기록되나 MB102(9V 1A 입력) 연결 시 서보·레이저 무반응, RPi 5V 직결 시 정상 작동.
- **원인**: MB102 레일 접촉·공통 GND·AMS1117 전류 한계(~700mA)로 기동 전류 공급 실패. 3핀 레이저는 Active-HIGH 타입이며 3.3V 구동 시 밝은 벽면에서 시인성이 낮음(5V 구동 시 ~25~35mA로 파이 전원 영향 미미).
- **조치**: RPi 5V 공통 허브(브레드보드 M-F 중계) 및 레이저 5V + `GPIO 12` 연결 확정.

### H/W-2. Tilt 서보 무반응 격리 (`ch0` → `ch2`)
- **현상**: 조립 후 Pan(`ch1`)만 동작하고 Tilt(`ch0`) 무반응.
- **원인 격리**: `pca9685_servo.py`로 `ch8`과 `ch2`에 동일 모터를 꽂아 스윕해 정상 동작 확인 → 모터 고장이 아니라 PCA9685 `ch0` 헤더 접촉/납땜 불량으로 확정.
- **조치** (`4162fcb`): `tilt_channel`을 `0` → `2`로 변경 (`config.py`, `configs/baseline.json`, `lan-pi` `config.json`, `scripts/tracker_standalone.py`).

### H/W-3. 2축 브래킷 기구 마찰 해소
- **현상**: Tilt 모터 정상 확인 후에도 브래킷 결합 시 상하 회전 구속.
- **원인 및 조치**: SG90 저토크 대비 반대쪽 플라스틱 피벗 홀더 유격 부족 → 피벗 홀 내부를 살짝 깎아 유격 확보 후 정상 회전 확인.

### H/W-4. 카메라 180° 장착 보정 (`hflip`, `vflip`)
- **현상**: Pi Camera V2의 CSI 리본 케이블이 위쪽으로 빠져나오도록 하단 고정되어 영상이 180° 뒤집힘.
- **조치** (`6d090bd`): `configs/*.json` 및 `tracker_standalone.py`에 `hflip: true`, `vflip: true` 적용 후 실제 캡처 프레임에서 정립 확인.

### H/W-5. 물리 가동 한계 및 상대 영점(`0°`) 재정의
- **현상**: Tilt는 `90°`에서 정면 수평(`y ≈ 36%`)을 보며 `90° → 130°`로 증가할수록 아래를 바라봄(`90°` 미만은 천장/불필요 영역). Pan은 `90°` 정면 기준 좌우 `±40°` 필요.
- **조치** (`863b773`):
  - `Pan (CH1)`: `50.0° ~ 130.0°` (`pan_center=90.0°`, UI 상대 표기 `-40.0° ~ +40.0°`)
  - `Tilt (CH2)`: `90.0° ~ 130.0°` (`tilt_center=90.0°`, UI 상대 표기 `0.0° ~ +40.0°`)
  - 미캘리브레이션 선형 fallback도 화면 아래(`v → 1`)일 때 `tilt → tilt_max(130°)`로 내려가도록 일치시킴.

### S/W-1. 자동 9점 스캔 시 카메라 프리징(데드락) 해결
- **현상**: `tracker_app.py` 웹 UI에서 `자동 9점 스캔` 클릭 시 영상 스트림과 `/api/status` 응답 정지(`throttled=0x0`으로 전원 무관).
- **원인**: `start_auto_calibration()`이 비재진입 `threading.Lock()`을 보유한 채 `set_mode("CALIBRATE")` 내부의 동일 락을 재획득하려다 자기 데드락 발생.
- **조치**: `threading.RLock()`으로 교체하고 단일 통합 파일([tracker_standalone.py](file:///home/yh/projects/embed-tracker/scripts/tracker_standalone.py))에 반영.

### S/W-2. 9점 캘리브레이션 후 15~20cm 조준 오차 분석 및 수정
- **현상**: 9점 스캔 완료(`calibrated: true`) 후에도 실제 조준 시 전 방향 15~20cm 수준 오차 발생.
- **원인 분석 (저장된 9점 실측 재투영 검증)**:
  1. `cv2.findHomography(src, dst, cv2.RANSAC, 2.0)`의 2° 임계값 때문에 오른쪽 열 3점(`pt1`, `pt6`, `pt7`)이 이상치(`inlier=0`)로 버려져 **`6.37° ~ 11.84°` 예측 오차**가 발생함:
     - `pt1 (59.6, 94.8)` → 예측 `(53.5, 96.5)`, 오차 `6.37°` (`inlier=0`)
     - `pt6 (59.6, 110.0)` → 예측 `(50.7, 117.8)`, 오차 `11.84°` (`inlier=0`)
     - `pt7 (59.6, 125.2)` → 예측 `(50.2, 129.6)`, 오차 `10.38°` (`inlier=0`)
  2. 뒤쪽 벽/의자/바닥(2~3m, 코너 포함)에서 캘리브레이션한 뒤 앞쪽(0.5~1m) 물체를 비추면 카메라-타워 기선 간격으로 인해 시차(parallax) 오차가 추가됨.
- **조치** (`91aac6e` + 회귀 테스트):
  - `homography.py`와 `tracker_standalone.py` 모두 전체 9점을 반영하는 최소자승 `cv2.findHomography(src, dst, 0)`으로 교체 → 동일 9점 기준 오차가 **`0.45° ~ 3.49°`**로 개선됨.
  - 시연 시에는 **실제 타겟이 놓이는 거리 평면**에서 9점 스캔을 수행하여 시차 오차까지 최소화하도록 절차 확립.

---

## 3. 1GB RAM 환경 실측 성능 요약 (`lan-pi`, Raspberry Pi 3B Rev 1.2)

### 합성 90프레임 파이프라인 비교 (`scripts/run_local_benchmark.py` on `lan-pi`)
| 지표 | M1 Baseline | M3 Optimized | 개선 폭 |
|---|---:|---:|---:|
| `detect_p50_ms` (검출 지연) | `14.52 ms` | `1.30 ms` | **`-13.22 ms` (~11x)** |
| `e2e_p50_ms` (종단 지연) | `14.95 ms` | `2.53 ms` | **`-12.42 ms`** |
| `fps_est` (처리 가능 FPS) | `66.35` | `372.59` | **`+306.24`** |
| `rss_max_mb` (최대 메모리) | `63.95 MB` | `63.95 MB` | 1GB의 ~6.4% |
| `jitter_deg_std` (서보 떨림) | `1.17°` | `0.76°` | **`-0.41°`** |

### 실카메라(`Picamera2`) 2초 라이브 비교 (`results/live_m1.jsonl` vs `live_m3.jsonl`)
| 지표 | M1 Baseline | M3 Optimized | 비고 |
|---|---:|---:|---|
| `frames` (2초) | `53` | `53` | ~26.5 FPS 실캡처 |
| `e2e_p50_ms` | `16.57 ms` | `17.14 ms` | 미검출 시 전체프레임 폴백 포함 |
| `rss_max_mb` | `79.68 MB` | `80.01 MB` | 1GB RAM 대비 ~8% 이내 |
| `jitter_deg_std` | **`4.93°`** | **`1.70°`** | **간헐 검출 흔들림 -65.5%** |
