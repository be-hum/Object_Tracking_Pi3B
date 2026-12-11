# Embed-Tracker Implementation Plan

> **For agentic workers:** Implement this plan task-by-task using `invoke_subagent` (or inline execution). Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build `embed-tracker`, a modular 5-layer object tracking framework with SSH remote servo/tracker control (`lan-pi`), 1GB RAM optimizations, jitter-suppressed servo control, on-demand MJPEG preview, and milestone-by-milestone benchmark comparison.

**Architecture:** `embed-tracker` separates `FrameSource`, `TargetDetector`, `StateEstimator`, `TurretController`, and `TurretActuator` behind strict `ABC` interfaces and a `ComponentRegistry`, executed by `PipelineRunner` with per-cycle JSONL metrics. Milestone 1 establishes the synchronous baseline framework and `ssh lan-pi` remote CLI/session; Milestone 2 adds a drop-oldest capture slot and ROI-first detection; Milestone 3 adds a 2D constant-velocity Kalman estimator and deadband/hysteresis/rate-limited controller; Milestone 4 adds 4+ point Homography calibration, on-demand loopback MJPEG preview over `ssh -L`, and swappable plugins + benchmark comparison.

**Tech Stack:** Python `>=3.11` (local `3.14.4` with `uv` `.venv`, `lan-pi` `/usr/bin/python3` `3.13.5`), `numpy`, `opencv-python-headless` / `cv2`, `pytest`, `picamera2` (on Pi), `smbus2` (on Pi), `lgpio` (on Pi), stdlib `subprocess`/`http.server`/`json`/`rsync`/`ssh`.

**Spec:** [2026-12-11-embed-tracker-design.md](file:///home/yh/projects/embed-tracker/docs/superpowers/specs/2026-12-11-embed-tracker-design.md)

## Global Constraints

- Target board: `lan-pi` (`192.168.137.50`, user `rpi`, Raspberry Pi 3 Model B Rev 1.2, 1GB RAM, `/usr/bin/python3`).
- Hardware wiring: PCA9685 on I2C bus `1`, address `0x40`, `50Hz`, pulse `500~2400us`; Pan channel `1` (`60.0° ~ 120.0°`, center `90.0°`); Tilt channel `0` (`60.0° ~ 120.0°`, center `90.0°`); Laser on BCM `GPIO 12`, `active_high=True`, default `armed=False`.
- Frame contract: every `FrameSource` yields `FramePacket` with `image: np.ndarray` (`BGR uint8`, shape `H x W x 3`) and monotonic `timestamp_ns: int`.
- Safety: double clamping (`TurretController` and `TurretActuator`), laser interlock (`armed=False` default), `lost_timeout_s` laser auto-off, and guaranteed `force_off()` + `release()` in `finally` on `SIGINT`/`SIGTERM`/exceptions/`EOF`.
- Local `ssh_remote` CLI uses Python stdlib only so it runs without `cv2` installed globally; core `embed_tracker` tests run in local `.venv` with `pytest`, `numpy`, and `opencv-python-headless`.
- Incremental Git history: commit each task/milestone cleanly so M1 -> M2 -> M3 -> M4 performance deltas can be reproduced from Git history.

## Review Focus

1. Collinear, duplicate, or `<4` calibration points in `TurretCalibrator` -> must not crash or emit `NaN`/unclamped angles; falls back to safe linear center mapping.
2. Non-finite (`NaN`/`inf`) or out-of-range pan/tilt inputs via CLI, config, or JSON-line SSH session -> rejected with explicit error before reaching I2C writes.
3. `SIGINT`/`SIGTERM`/SSH pipe closure (`EOF`/`BrokenPipeError`) while laser is armed -> `finally` forces laser OFF and releases PWM without masking or raising secondary errors.
4. Target occlusion vs permanent loss -> brief occlusion coasts safely, exceeding `lost_timeout_s` forces `laser_on=False`.
5. ROI crop near image boundaries or sudden target jump outside ROI -> ROI bounds clamped to `[0..W, 0..H]` and ROI miss immediately falls back to full-frame search.

---

## File Map

- `pyproject.toml`: Package metadata, `embed-tracker` (`ssh_remote.cli:main`) and `embed-tracker-pi` (`cli.pi_cli:main`) entrypoints, pytest configuration.
- `configs/baseline.json`, `configs/optimized.json`, `configs/color_blob_demo.json`: Declarative pipeline configs for M1 baseline, M2/M3 optimized tracking, and M4 plugin swap demo.
- `src/embed_tracker/core/types.py`: Standard dataclasses (`FramePacket`, `Detection`, `TargetState`, `TurretPose`, `TurretCommand`, `CycleMetrics`).
- `src/embed_tracker/core/interfaces.py`: Abstract base classes (`FrameSource`, `TargetDetector`, `StateEstimator`, `TurretController`, `TurretActuator`).
- `src/embed_tracker/core/config.py`: Config dataclasses, validation, JSON load/save.
- `src/embed_tracker/core/registry.py`: `ComponentRegistry` and `build_default_registry()`.
- `src/embed_tracker/core/runner.py`: `PipelineRunner` with timing, RSS measurement, `lost_timeout_s` laser fail-safe, JSONL logging, and `try...finally` cleanup.
- `src/embed_tracker/actuators/mock.py`: `MockActuator` recording pose history and enforcing range + arming rules.
- `src/embed_tracker/actuators/pca9685_laser.py`: `PCA9685LaserActuator` (`smbus2` + `lgpio`, injectable backends for unit testing).
- `src/embed_tracker/sources/synthetic.py`: `SyntheticSource` generating deterministic tennis-ball frames.
- `src/embed_tracker/sources/video_file.py`: `VideoFileSource` for recorded video replay.
- `src/embed_tracker/sources/picamera2_src.py`: `PiCamera2Source` supporting sync mode (M1) and drop-oldest `slot=1` background capture thread (M2).
- `src/embed_tracker/detectors/tennis_ball.py`: `TennisBallDetector` supporting full-frame HSV+circularity (M1) and dynamic ROI crop with full-frame fallback (M2).
- `src/embed_tracker/detectors/color_blob.py`: `ColorBlobDetector` plugin demo (M4).
- `src/embed_tracker/estimators/passthrough.py`: `PassThroughEstimator` (M1).
- `src/embed_tracker/estimators/kalman.py`: `KalmanEstimator` 2D constant-velocity filter + lead prediction (M3).
- `src/embed_tracker/estimators/ema.py`: `EmaEstimator` comparison estimator (M4).
- `src/embed_tracker/controllers/homography.py`: `TurretCalibrator` (`fit`, `upsert_point`, `predict`, linear fallback).
- `src/embed_tracker/controllers/direct.py`: `DirectHomographyController` (M1).
- `src/embed_tracker/controllers/profiled.py`: `ProfiledHomographyController` deadband + hysteresis + step/accel limiting (M3).
- `src/embed_tracker/preview/mjpeg.py`: `MjpegPreviewServer` serving annotated JPEG frames on `127.0.0.1:8088` (M4).
- `src/embed_tracker/cli/pi_cli.py`: Onboard CLI (`servo`, `session`, `track`, `calibrate`).
- `src/embed_tracker/bench/report.py`: JSONL metric aggregator and M1..M4 comparison table formatter.
- `src/embed_tracker/ssh_remote/client.py`: `RemotePiClient` (`deploy`, `run_pi_command`, `preview_tunnel`) and `RemoteServoSession` (persistent `ssh -T` JSON-line worker).
- `src/embed_tracker/ssh_remote/cli.py`: Local PC `embed-tracker` CLI.

---

## Milestone 1: Baseline Framework & SSH Servo Control

### Task 1: Project Scaffolding, Core Types, Interfaces, and Config

**Files:**
- Create: `pyproject.toml`
- Create: `src/embed_tracker/__init__.py`
- Create: `src/embed_tracker/core/__init__.py`
- Create: `src/embed_tracker/core/types.py`
- Create: `src/embed_tracker/core/interfaces.py`
- Create: `src/embed_tracker/core/config.py`
- Create: `configs/baseline.json`
- Test: `tests/test_core_config.py`

**Interfaces:**
- Produces:
  - `FramePacket(frame_id: int, timestamp_ns: int, image: np.ndarray, width: int, height: int)`
  - `Detection(u: float, v: float, radius_px: float, confidence: float, bbox: tuple[int, int, int, int])`
  - `TargetState(u: float, v: float, vu: float, vv: float, visible: bool, confidence: float, timestamp_ns: int)`
  - `TurretPose(pan_deg: float, tilt_deg: float, laser_on: bool)`
  - `TurretCommand(pan_deg: float, tilt_deg: float, laser_on: bool, reason: str)`
  - `CycleMetrics(frame_id: int, capture_ms: float, detect_ms: float, control_ms: float, e2e_ms: float, rss_mb: float, target_u: float | None, target_v: float | None, pan_deg: float, tilt_deg: float, servo_delta_deg: float, laser_on: bool)`
  - `FrameSource`, `TargetDetector`, `StateEstimator`, `TurretController`, `TurretActuator`
  - `load_config(path: str | Path) -> dict[str, Any]`, `validate_servo_bounds(servo_cfg: dict[str, Any]) -> None`

- [ ] **Step 1: Set up local `.venv` with `uv` for testing**

```bash
cd /home/yh/projects/embed-tracker
uv venv .venv
uv pip install --python .venv/bin/python pytest numpy opencv-python-headless
```

- [ ] **Step 2: Write `pyproject.toml` and package init files**

Create `pyproject.toml`:
```toml
[build-system]
requires = ["setuptools>=68"]
build-backend = "setuptools.build_meta"

[project]
name = "embed-tracker"
version = "0.1.0"
description = "Lightweight embedded object tracking framework for Raspberry Pi + SSH servo control"
requires-python = ">=3.11"
dependencies = []

[project.scripts]
embed-tracker = "embed_tracker.ssh_remote.cli:main"
embed-tracker-pi = "embed_tracker.cli.pi_cli:main"

[tool.setuptools.packages.find]
where = ["src"]

[tool.pytest.ini_options]
pythonpath = ["src"]
testpaths = ["tests"]
```

Create `src/embed_tracker/__init__.py` and `src/embed_tracker/core/__init__.py` (empty or exporting version).

- [ ] **Step 3: Write the failing test in `tests/test_core_config.py`**

```python
import json
import math
import pytest

from embed_tracker.core.config import DEFAULT_CONFIG, load_config, validate_servo_bounds
from embed_tracker.core.types import FramePacket, TurretCommand


def test_load_config_merges_defaults_and_validates_bounds(tmp_path):
    cfg_file = tmp_path / "cfg.json"
    cfg_file.write_text(json.dumps({"servo": {"pan_min": 65.0, "pan_max": 115.0}}))

    cfg = load_config(cfg_file)
    assert cfg["servo"]["pan_min"] == 65.0
    assert cfg["servo"]["pan_max"] == 115.0
    assert cfg["servo"]["tilt_channel"] == 0
    assert cfg["servo"]["pan_channel"] == 1
    assert cfg["laser"]["gpio_pin"] == 12


def test_validate_servo_bounds_rejects_inverted_or_nan_limits():
    bad = dict(DEFAULT_CONFIG["servo"], pan_min=130.0, pan_max=100.0)
    with pytest.raises(ValueError):
        validate_servo_bounds(bad)

    bad_nan = dict(DEFAULT_CONFIG["servo"], pan_center=math.nan)
    with pytest.raises(ValueError):
        validate_servo_bounds(bad_nan)


def test_core_dataclasses_construct_cleanly():
    import numpy as np

    img = np.zeros((10, 20, 3), dtype=np.uint8)
    pkt = FramePacket(frame_id=1, timestamp_ns=1000, image=img, width=20, height=10)
    cmd = TurretCommand(pan_deg=90.0, tilt_deg=90.0, laser_on=False, reason="init")
    assert pkt.width == 20 and cmd.reason == "init"
```

- [ ] **Step 4: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_core_config.py -v`
Expected: FAIL with `ModuleNotFoundError: No module named 'embed_tracker.core.config'`.

- [ ] **Step 5: Implement `types.py`, `interfaces.py`, `config.py`, and `configs/baseline.json`**

Create `src/embed_tracker/core/types.py`:
```python
"""Standard data structures shared across all embed_tracker pipeline stages."""

from dataclasses import asdict, dataclass
from typing import Any
import numpy as np


@dataclass(slots=True)
class FramePacket:
    frame_id: int
    timestamp_ns: int
    image: np.ndarray  # BGR uint8, shape (H, W, 3)
    width: int
    height: int


@dataclass(slots=True)
class Detection:
    u: float
    v: float
    radius_px: float
    confidence: float
    bbox: tuple[int, int, int, int]  # (x, y, w, h)


@dataclass(slots=True)
class TargetState:
    u: float
    v: float
    vu: float
    vv: float
    visible: bool
    confidence: float
    timestamp_ns: int


@dataclass(slots=True)
class TurretPose:
    pan_deg: float
    tilt_deg: float
    laser_on: bool


@dataclass(slots=True)
class TurretCommand:
    pan_deg: float
    tilt_deg: float
    laser_on: bool
    reason: str


@dataclass(slots=True)
class CycleMetrics:
    frame_id: int
    capture_ms: float
    detect_ms: float
    control_ms: float
    e2e_ms: float
    rss_mb: float
    target_u: float | None
    target_v: float | None
    pan_deg: float
    tilt_deg: float
    servo_delta_deg: float
    laser_on: bool

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)
```

Create `src/embed_tracker/core/interfaces.py`:
```python
"""Abstract interfaces defining the 5-stage tracking framework."""

from abc import ABC, abstractmethod
from embed_tracker.core.types import (
    Detection,
    FramePacket,
    TargetState,
    TurretCommand,
    TurretPose,
)


class FrameSource(ABC):
    @abstractmethod
    def start(self) -> None:
        """Open camera or video stream."""

    @abstractmethod
    def read(self, timeout_s: float = 1.0) -> FramePacket | None:
        """Return next BGR FramePacket or None on timeout/EOF."""

    @abstractmethod
    def stop(self) -> None:
        """Release underlying capture resources."""


class TargetDetector(ABC):
    @abstractmethod
    def detect(
        self,
        frame: FramePacket,
        roi_hint: tuple[int, int, int, int] | None = None,
    ) -> Detection | None:
        """Detect target inside frame, optionally prioritizing roi_hint (x, y, w, h)."""


class StateEstimator(ABC):
    @abstractmethod
    def reset(self) -> None:
        """Reset filter internal state."""

    @abstractmethod
    def update(self, detection: Detection | None, timestamp_ns: int) -> TargetState:
        """Update state estimate from current detection (or None if missed)."""


class TurretController(ABC):
    @abstractmethod
    def compute(
        self,
        state: TargetState,
        current_pose: TurretPose,
        dt: float,
    ) -> TurretCommand:
        """Compute next clamped servo + laser command."""


class TurretActuator(ABC):
    @abstractmethod
    def initialize(self) -> None:
        """Initialize servo driver and laser GPIO in safe disarmed state."""

    @abstractmethod
    def apply(self, cmd: TurretCommand) -> TurretPose:
        """Apply pan/tilt/laser command and return resulting pose."""

    @abstractmethod
    def set_armed(self, armed: bool) -> None:
        """Enable or disable laser output interlock."""

    @abstractmethod
    def release(self) -> None:
        """Disable servo PWM and turn off laser."""

    @abstractmethod
    def emergency_stop(self) -> None:
        """Force laser off immediately and release servos."""
```

Create `src/embed_tracker/core/config.py`:
```python
"""Configuration defaults, deep merge, and safety validation."""

import copy
import json
import math
from pathlib import Path
from typing import Any

DEFAULT_CONFIG: dict[str, Any] = {
    "pipeline": {
        "source": {"type": "picamera2", "params": {"size": [640, 480], "fps": 30, "drop_oldest": False}},
        "detector": {"type": "tennis_ball", "params": {"use_roi": False}},
        "estimator": {"type": "passthrough", "params": {}},
        "controller": {"type": "direct_homography", "params": {}},
        "actuator": {"type": "pca9685_laser", "params": {}},
    },
    "servo": {
        "bus": 1,
        "address": 0x40,
        "freq_hz": 50,
        "min_us": 500,
        "max_us": 2400,
        "pan_channel": 1,
        "tilt_channel": 0,
        "pan_min": 60.0,
        "pan_max": 120.0,
        "tilt_min": 60.0,
        "tilt_max": 120.0,
        "pan_center": 90.0,
        "tilt_center": 90.0,
    },
    "laser": {
        "gpio_pin": 12,
        "active_high": True,
    },
    "tracking": {
        "control_hz": 30.0,
        "lost_timeout_s": 0.5,
    },
    "calibration": {
        "points": [],
    },
}


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    merged = copy.deepcopy(base)
    for key, val in override.items():
        if isinstance(val, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_merge(merged[key], val)
        else:
            merged[key] = copy.deepcopy(val)
    return merged


def validate_servo_bounds(servo_cfg: dict[str, Any]) -> None:
    numeric_keys = ("pan_min", "pan_max", "tilt_min", "tilt_max", "pan_center", "tilt_center")
    for k in numeric_keys:
        val = float(servo_cfg[k])
        if not math.isfinite(val):
            raise ValueError(f"Non-finite servo config value for {k}: {val}")
    if servo_cfg["pan_min"] >= servo_cfg["pan_max"]:
        raise ValueError("pan_min must be < pan_max")
    if servo_cfg["tilt_min"] >= servo_cfg["tilt_max"]:
        raise ValueError("tilt_min must be < tilt_max")
    if not (servo_cfg["pan_min"] <= servo_cfg["pan_center"] <= servo_cfg["pan_max"]):
        raise ValueError("pan_center must lie within [pan_min, pan_max]")
    if not (servo_cfg["tilt_min"] <= servo_cfg["tilt_center"] <= servo_cfg["tilt_max"]):
        raise ValueError("tilt_center must lie within [tilt_min, tilt_max]")
    if servo_cfg["pan_channel"] == servo_cfg["tilt_channel"]:
        raise ValueError("pan_channel and tilt_channel must differ")


def load_config(path: str | Path | None = None) -> dict[str, Any]:
    if path is None:
        cfg = copy.deepcopy(DEFAULT_CONFIG)
    else:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(raw, dict):
            raise ValueError("Config root must be a JSON object")
        cfg = _deep_merge(DEFAULT_CONFIG, raw)
    validate_servo_bounds(cfg["servo"])
    return cfg


def save_config(cfg: dict[str, Any], path: str | Path) -> None:
    validate_servo_bounds(cfg["servo"])
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
```

Create `configs/baseline.json` matching `DEFAULT_CONFIG`.

- [ ] **Step 6: Run tests and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_core_config.py -v`
Expected: PASS (3 passed).

```bash
cd /home/yh/projects/embed-tracker
git add pyproject.toml configs/baseline.json src/embed_tracker/__init__.py src/embed_tracker/core/__init__.py src/embed_tracker/core/types.py src/embed_tracker/core/interfaces.py src/embed_tracker/core/config.py tests/test_core_config.py
git commit -m "feat(core): add 5-layer framework types, interfaces, and config validation"
```

---

### Task 2: Hardware Actuator (`PCA9685LaserActuator`) & `MockActuator`

**Files:**
- Create: `src/embed_tracker/actuators/__init__.py`
- Create: `src/embed_tracker/actuators/mock.py`
- Create: `src/embed_tracker/actuators/pca9685_laser.py`
- Test: `tests/test_actuators.py`

**Interfaces:**
- Consumes: `TurretActuator`, `TurretCommand`, `TurretPose`, `validate_servo_bounds`
- Produces:
  - `MockActuator(servo_cfg: dict[str, Any])` (also exposes `.history: list[TurretPose]`, `.released: bool`)
  - `PCA9685LaserActuator(servo_cfg: dict[str, Any], laser_cfg: dict[str, Any], bus_factory=None, gpio_backend=None)`
  - `clamp_angle(value: float, lo: float, hi: float) -> float`

- [ ] **Step 1: Write the failing test in `tests/test_actuators.py`**

```python
import math
import pytest

from embed_tracker.actuators.mock import MockActuator
from embed_tracker.actuators.pca9685_laser import PCA9685LaserActuator
from embed_tracker.core.config import DEFAULT_CONFIG
from embed_tracker.core.types import TurretCommand


class FakeSMBus:
    def __init__(self):
        self.regs = {0x00: 0x10}
        self.writes = []

    def read_byte_data(self, addr, reg):
        return self.regs.get(reg, 0)

    def write_byte_data(self, addr, reg, val):
        self.regs[reg] = val & 0xFF
        self.writes.append((addr, reg, val & 0xFF))

    def write_i2c_block_data(self, addr, reg, data):
        self.writes.append((addr, reg, list(data)))

    def close(self):
        self.writes.append(("close",))


class FakeLgpio:
    def __init__(self):
        self.writes = []
        self.freed = []

    def gpiochip_open(self, idx):
        return 42

    def gpio_claim_output(self, h, pin, level):
        self.writes.append((pin, level))

    def gpio_write(self, h, pin, level):
        self.writes.append((pin, level))

    def gpio_free(self, h, pin):
        self.freed.append((h, pin))

    def gpiochip_close(self, h):
        self.freed.append(("close", h))


def test_mock_actuator_clamps_and_enforces_laser_interlock():
    act = MockActuator(DEFAULT_CONFIG["servo"])
    act.initialize()
    pose = act.apply(TurretCommand(pan_deg=200.0, tilt_deg=-10.0, laser_on=True, reason="test"))
    assert pose.pan_deg == 120.0
    assert pose.tilt_deg == 60.0
    assert pose.laser_on is False  # disarmed by default

    act.set_armed(True)
    pose2 = act.apply(TurretCommand(pan_deg=90.0, tilt_deg=90.0, laser_on=True, reason="armed"))
    assert pose2.laser_on is True

    act.emergency_stop()
    assert act.released is True
    assert act.current_pose.laser_on is False


def test_pca9685_actuator_rejects_nan_and_cleans_up_on_emergency_stop():
    bus = FakeSMBus()
    gpio = FakeLgpio()
    act = PCA9685LaserActuator(
        DEFAULT_CONFIG["servo"],
        DEFAULT_CONFIG["laser"],
        bus_factory=lambda _: bus,
        gpio_backend=gpio,
    )
    act.initialize()
    with pytest.raises(ValueError):
        act.apply(TurretCommand(pan_deg=math.nan, tilt_deg=90.0, laser_on=False, reason="bad"))

    act.set_armed(True)
    pose = act.apply(TurretCommand(pan_deg=90.0, tilt_deg=90.0, laser_on=True, reason="ok"))
    assert pose.laser_on is True
    act.emergency_stop()
    assert gpio.writes[-1] == (12, 0)
    assert ("close", 42) in gpio.freed
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_actuators.py -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `mock.py` and `pca9685_laser.py`**

Create `src/embed_tracker/actuators/__init__.py` (empty).

Create `src/embed_tracker/actuators/mock.py`:
```python
"""In-memory mock actuator for hardware-free unit and pipeline testing."""

import math
from typing import Any
from embed_tracker.core.interfaces import TurretActuator
from embed_tracker.core.types import TurretCommand, TurretPose


def clamp_angle(value: float, lo: float, hi: float) -> float:
    fval = float(value)
    if not math.isfinite(fval):
        raise ValueError(f"Non-finite angle: {value}")
    return max(float(lo), min(float(hi), fval))


class MockActuator(TurretActuator):
    def __init__(self, servo_cfg: dict[str, Any]):
        self.servo_cfg = dict(servo_cfg)
        self.armed = False
        self.released = False
        self.current_pose = TurretPose(
            pan_deg=float(servo_cfg["pan_center"]),
            tilt_deg=float(servo_cfg["tilt_center"]),
            laser_on=False,
        )
        self.history: list[TurretPose] = []

    def initialize(self) -> None:
        self.released = False
        self.armed = False
        self.current_pose = TurretPose(
            pan_deg=float(self.servo_cfg["pan_center"]),
            tilt_deg=float(self.servo_cfg["tilt_center"]),
            laser_on=False,
        )
        self.history.clear()

    def set_armed(self, armed: bool) -> None:
        self.armed = bool(armed)
        if not self.armed:
            self.current_pose = TurretPose(
                self.current_pose.pan_deg,
                self.current_pose.tilt_deg,
                False,
            )

    def apply(self, cmd: TurretCommand) -> TurretPose:
        self.released = False
        pan = clamp_angle(cmd.pan_deg, self.servo_cfg["pan_min"], self.servo_cfg["pan_max"])
        tilt = clamp_angle(cmd.tilt_deg, self.servo_cfg["tilt_min"], self.servo_cfg["tilt_max"])
        laser = bool(cmd.laser_on) and self.armed
        self.current_pose = TurretPose(pan_deg=pan, tilt_deg=tilt, laser_on=laser)
        self.history.append(self.current_pose)
        return self.current_pose

    def release(self) -> None:
        self.released = True
        self.current_pose = TurretPose(
            self.current_pose.pan_deg,
            self.current_pose.tilt_deg,
            False,
        )

    def emergency_stop(self) -> None:
        self.armed = False
        self.release()
```

Create `src/embed_tracker/actuators/pca9685_laser.py`:
```python
"""PCA9685 I2C 16-channel PWM servo + lgpio 3-pin laser actuator."""

import math
import time
from typing import Any
from embed_tracker.actuators.mock import clamp_angle
from embed_tracker.core.interfaces import TurretActuator
from embed_tracker.core.types import TurretCommand, TurretPose

_MODE1 = 0x00
_MODE2 = 0x01
_LED0_ON_L = 0x06
_ALL_LED_ON_L = 0xFA
_PRESCALE = 0xFE

_MODE1_RESTART = 0x80
_MODE1_AI = 0x20
_MODE1_SLEEP = 0x10
_MODE2_OUTDRV = 0x04
_OSC_HZ = 25_000_000


class PCA9685LaserActuator(TurretActuator):
    def __init__(
        self,
        servo_cfg: dict[str, Any],
        laser_cfg: dict[str, Any],
        bus_factory: Any = None,
        gpio_backend: Any = None,
    ):
        self.servo_cfg = dict(servo_cfg)
        self.laser_cfg = dict(laser_cfg)
        self._bus_factory = bus_factory
        self._gpio = gpio_backend
        self._bus: Any = None
        self._gpio_handle: Any = None
        self._armed = False
        self.current_pose = TurretPose(
            pan_deg=float(servo_cfg["pan_center"]),
            tilt_deg=float(servo_cfg["tilt_center"]),
            laser_on=False,
        )

    def initialize(self) -> None:
        if self._bus_factory is None:
            from smbus2 import SMBus  # type: ignore
            self._bus_factory = SMBus
        if self._gpio is None:
            import lgpio  # type: ignore
            self._gpio = lgpio

        addr = int(self.servo_cfg["address"])
        bus_num = int(self.servo_cfg["bus"])
        freq_hz = int(self.servo_cfg["freq_hz"])

        self._bus = self._bus_factory(bus_num)
        self._init_pca9685(addr, freq_hz)

        pin = int(self.laser_cfg["gpio_pin"])
        off_level = 0 if bool(self.laser_cfg["active_high"]) else 1
        self._gpio_handle = self._gpio.gpiochip_open(0)
        self._gpio.gpio_claim_output(self._gpio_handle, pin, off_level)
        self._armed = False
        self._write_laser(False)

    def _init_pca9685(self, addr: int, freq_hz: int) -> None:
        self._bus.write_byte_data(addr, _MODE2, _MODE2_OUTDRV)
        self._bus.write_byte_data(addr, _MODE1, _MODE1_AI)
        time.sleep(0.005)
        old_mode = self._bus.read_byte_data(addr, _MODE1)
        prescale = round(_OSC_HZ / (4096.0 * freq_hz)) - 1
        self._bus.write_byte_data(addr, _MODE1, (old_mode & 0x7F) | _MODE1_SLEEP)
        self._bus.write_byte_data(addr, _PRESCALE, prescale & 0xFF)
        self._bus.write_byte_data(addr, _MODE1, old_mode & ~_MODE1_SLEEP)
        time.sleep(0.005)
        self._bus.write_byte_data(addr, _MODE1, old_mode | _MODE1_RESTART | _MODE1_AI)

    def _angle_to_off_tick(self, angle_deg: float) -> int:
        min_us = float(self.servo_cfg["min_us"])
        max_us = float(self.servo_cfg["max_us"])
        freq_hz = float(self.servo_cfg["freq_hz"])
        pulse_us = min_us + (max(0.0, min(180.0, angle_deg)) / 180.0) * (max_us - min_us)
        period_us = 1_000_000.0 / freq_hz
        tick = int(round((pulse_us / period_us) * 4096.0))
        return max(0, min(4095, tick))

    def _write_servo(self, channel: int, angle_deg: float) -> None:
        if self._bus is None:
            raise RuntimeError("PCA9685 bus is not initialized")
        addr = int(self.servo_cfg["address"])
        off_tick = self._angle_to_off_tick(angle_deg)
        reg = _LED0_ON_L + 4 * int(channel)
        self._bus.write_i2c_block_data(addr, reg, [0, 0, off_tick & 0xFF, (off_tick >> 8) & 0x0F])

    def _write_laser(self, on: bool) -> None:
        if self._gpio is None or self._gpio_handle is None:
            return
        pin = int(self.laser_cfg["gpio_pin"])
        active_high = bool(self.laser_cfg["active_high"])
        level = (1 if on else 0) if active_high else (0 if on else 1)
        self._gpio.gpio_write(self._gpio_handle, pin, level)

    def set_armed(self, armed: bool) -> None:
        self._armed = bool(armed)
        if not self._armed:
            self._write_laser(False)
            self.current_pose = TurretPose(self.current_pose.pan_deg, self.current_pose.tilt_deg, False)

    def apply(self, cmd: TurretCommand) -> TurretPose:
        pan = clamp_angle(cmd.pan_deg, self.servo_cfg["pan_min"], self.servo_cfg["pan_max"])
        tilt = clamp_angle(cmd.tilt_deg, self.servo_cfg["tilt_min"], self.servo_cfg["tilt_max"])
        self._write_servo(int(self.servo_cfg["pan_channel"]), pan)
        self._write_servo(int(self.servo_cfg["tilt_channel"]), tilt)
        laser_on = bool(cmd.laser_on) and self._armed
        self._write_laser(laser_on)
        self.current_pose = TurretPose(pan_deg=pan, tilt_deg=tilt, laser_on=laser_on)
        return self.current_pose

    def release(self) -> None:
        try:
            self._write_laser(False)
        finally:
            if self._bus is not None:
                try:
                    addr = int(self.servo_cfg["address"])
                    self._bus.write_i2c_block_data(addr, _ALL_LED_ON_L, [0, 0, 0, 0x10])
                except Exception:
                    pass
        self.current_pose = TurretPose(self.current_pose.pan_deg, self.current_pose.tilt_deg, False)

    def emergency_stop(self) -> None:
        self._armed = False
        try:
            self.release()
        finally:
            if self._gpio is not None and self._gpio_handle is not None:
                try:
                    self._gpio.gpio_free(self._gpio_handle, int(self.laser_cfg["gpio_pin"]))
                except Exception:
                    pass
                try:
                    self._gpio.gpiochip_close(self._gpio_handle)
                except Exception:
                    pass
                self._gpio_handle = None
            if self._bus is not None:
                try:
                    self._bus.close()
                except Exception:
                    pass
                self._bus = None
```

- [ ] **Step 4: Run tests and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_actuators.py -v`
Expected: PASS (2 passed).

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/actuators/__init__.py src/embed_tracker/actuators/mock.py src/embed_tracker/actuators/pca9685_laser.py tests/test_actuators.py
git commit -m "feat(actuators): add PCA9685/lgpio actuator and MockActuator with safety interlocks"
```

---

### Task 3: Frame Sources (`SyntheticSource`, `VideoFileSource`, `PiCamera2Source` Sync)

**Files:**
- Create: `src/embed_tracker/sources/__init__.py`
- Create: `src/embed_tracker/sources/synthetic.py`
- Create: `src/embed_tracker/sources/video_file.py`
- Create: `src/embed_tracker/sources/picamera2_src.py`
- Test: `tests/test_sources.py`

**Interfaces:**
- Consumes: `FrameSource`, `FramePacket`
- Produces:
  - `SyntheticSource(width=640, height=480, max_frames=60, ball_radius=18, fps=30.0, trajectory="circle")`
  - `VideoFileSource(path: str)`
  - `PiCamera2Source(size=(640, 480), fps=30, hflip=False, vflip=False, drop_oldest=False, picam_factory=None)`

- [ ] **Step 1: Write the failing test in `tests/test_sources.py`**

```python
from embed_tracker.sources.synthetic import SyntheticSource


def test_synthetic_source_produces_bgr_frames_and_stops_at_max_frames():
    src = SyntheticSource(width=320, height=240, max_frames=3, fps=1000.0)
    src.start()
    frames = []
    while (pkt := src.read(timeout_s=0.1)) is not None:
        frames.append(pkt)
    src.stop()

    assert len(frames) == 3
    assert frames[0].image.shape == (240, 320, 3)
    assert frames[0].image.dtype.name == "uint8"
    assert frames[1].frame_id == 1
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_sources.py -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `synthetic.py`, `video_file.py`, and `picamera2_src.py` (sync mode)**

Create `src/embed_tracker/sources/__init__.py` (empty).

Create `src/embed_tracker/sources/synthetic.py`:
```python
"""Deterministic synthetic tennis-ball frame generator for testing & replay."""

import math
import time
import cv2
import numpy as np
from embed_tracker.core.interfaces import FrameSource
from embed_tracker.core.types import FramePacket


class SyntheticSource(FrameSource):
    def __init__(
        self,
        width: int = 640,
        height: int = 480,
        max_frames: int = 120,
        ball_radius: int = 20,
        fps: float = 30.0,
        trajectory: str = "circle",
        noise_std: float = 0.0,
    ):
        self.width = int(width)
        self.height = int(height)
        self.max_frames = int(max_frames)
        self.ball_radius = int(ball_radius)
        self.fps = float(fps)
        self.trajectory = trajectory
        self.noise_std = float(noise_std)
        self._frame_id = 0
        self._started = False
        self._rng = np.random.default_rng(42)

    def start(self) -> None:
        self._frame_id = 0
        self._started = True

    def _ball_center(self, idx: int) -> tuple[int, int]:
        if self.trajectory == "static":
            return int(self.width * 0.65), int(self.height * 0.35)
        if self.trajectory == "linear":
            t = (idx % max(1, self.max_frames)) / max(1, self.max_frames - 1)
            return int(self.width * (0.2 + 0.6 * t)), int(self.height * (0.25 + 0.5 * t))
        angle = 2.0 * math.pi * (idx / 60.0)
        cx = int(self.width * (0.5 + 0.25 * math.cos(angle)))
        cy = int(self.height * (0.5 + 0.22 * math.sin(angle)))
        return cx, cy

    def read(self, timeout_s: float = 1.0) -> FramePacket | None:
        if not self._started or self._frame_id >= self.max_frames:
            return None
        img = np.full((self.height, self.width, 3), 35, dtype=np.uint8)
        cx, cy = self._ball_center(self._frame_id)
        if self.noise_std > 0:
            cx += int(self._rng.normal(0.0, self.noise_std))
            cy += int(self._rng.normal(0.0, self.noise_std))
        # Tennis-ball optic-yellow in BGR: (B=30, G=235, R=215) -> HSV H~32
        cv2.circle(img, (cx, cy), self.ball_radius, (30, 235, 215), -1)
        pkt = FramePacket(
            frame_id=self._frame_id,
            timestamp_ns=time.monotonic_ns(),
            image=img,
            width=self.width,
            height=self.height,
        )
        self._frame_id += 1
        return pkt

    def stop(self) -> None:
        self._started = False
```

Create `src/embed_tracker/sources/video_file.py`:
```python
"""OpenCV video file FrameSource."""

import time
import cv2
from embed_tracker.core.interfaces import FrameSource
from embed_tracker.core.types import FramePacket


class VideoFileSource(FrameSource):
    def __init__(self, path: str):
        self.path = path
        self._cap: cv2.VideoCapture | None = None
        self._frame_id = 0

    def start(self) -> None:
        self._cap = cv2.VideoCapture(self.path)
        if not self._cap.isOpened():
            raise RuntimeError(f"Failed to open video file: {self.path}")
        self._frame_id = 0

    def read(self, timeout_s: float = 1.0) -> FramePacket | None:
        if self._cap is None:
            return None
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return None
        h, w = frame.shape[:2]
        pkt = FramePacket(
            frame_id=self._frame_id,
            timestamp_ns=time.monotonic_ns(),
            image=frame,
            width=w,
            height=h,
        )
        self._frame_id += 1
        return pkt

    def stop(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
```

Create `src/embed_tracker/sources/picamera2_src.py`:
```python
"""Raspberry Pi Camera V2 FrameSource using Picamera2."""

import time
from typing import Any
import cv2
from embed_tracker.core.interfaces import FrameSource
from embed_tracker.core.types import FramePacket


class PiCamera2Source(FrameSource):
    def __init__(
        self,
        size: tuple[int, int] = (640, 480),
        fps: int = 30,
        hflip: bool = False,
        vflip: bool = False,
        drop_oldest: bool = False,
        picam_factory: Any = None,
    ):
        self.size = (int(size[0]), int(size[1]))
        self.fps = int(fps)
        self.hflip = bool(hflip)
        self.vflip = bool(vflip)
        self.drop_oldest = bool(drop_oldest)
        self._picam_factory = picam_factory
        self._picam: Any = None
        self._frame_id = 0

    def start(self) -> None:
        if self._picam_factory is None:
            from picamera2 import Picamera2  # type: ignore
            self._picam_factory = Picamera2
        self._picam = self._picam_factory()
        cfg = self._picam.create_video_configuration(
            main={"size": self.size, "format": "RGB888"},
            buffer_count=2,
        )
        self._picam.configure(cfg)
        frame_us = int(1_000_000 / max(1, self.fps))
        self._picam.set_controls({"FrameDurationLimits": (frame_us, frame_us)})
        self._picam.start()
        self._frame_id = 0

    def _capture_once(self) -> FramePacket:
        arr = self._picam.capture_array("main")
        bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        if self.hflip and self.vflip:
            bgr = cv2.flip(bgr, -1)
        elif self.hflip:
            bgr = cv2.flip(bgr, 1)
        elif self.vflip:
            bgr = cv2.flip(bgr, 0)
        h, w = bgr.shape[:2]
        pkt = FramePacket(
            frame_id=self._frame_id,
            timestamp_ns=time.monotonic_ns(),
            image=bgr,
            width=w,
            height=h,
        )
        self._frame_id += 1
        return pkt

    def read(self, timeout_s: float = 1.0) -> FramePacket | None:
        if self._picam is None:
            return None
        return self._capture_once()

    def stop(self) -> None:
        if self._picam is not None:
            try:
                self._picam.stop()
            finally:
                try:
                    self._picam.close()
                except Exception:
                    pass
                self._picam = None
```

- [ ] **Step 4: Run tests and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_sources.py -v`
Expected: PASS (1 passed).

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/sources/__init__.py src/embed_tracker/sources/synthetic.py src/embed_tracker/sources/video_file.py src/embed_tracker/sources/picamera2_src.py tests/test_sources.py
git commit -m "feat(sources): add SyntheticSource, VideoFileSource, and baseline PiCamera2Source"
```

---

### Task 4: Baseline `TennisBallDetector`, `PassThroughEstimator`, `TurretCalibrator`, and `DirectHomographyController`

**Files:**
- Create: `src/embed_tracker/detectors/__init__.py`
- Create: `src/embed_tracker/detectors/tennis_ball.py`
- Create: `src/embed_tracker/estimators/__init__.py`
- Create: `src/embed_tracker/estimators/passthrough.py`
- Create: `src/embed_tracker/controllers/__init__.py`
- Create: `src/embed_tracker/controllers/homography.py`
- Create: `src/embed_tracker/controllers/direct.py`
- Test: `tests/test_m1_vision_control.py`

**Interfaces:**
- Consumes: `TargetDetector`, `StateEstimator`, `TurretController`, `FramePacket`, `Detection`, `TargetState`, `TurretPose`, `TurretCommand`
- Produces:
  - `TennisBallDetector(h_min=22, h_max=55, s_min=80, s_max=255, v_min=60, v_max=255, min_radius_px=6.0, min_circularity=0.45, use_roi=False)`
  - `PassThroughEstimator()`
  - `TurretCalibrator(points=None)` with `.upsert_point(u, v, pan, tilt)`, `.predict(u, v, servo_cfg) -> tuple[float, float]`, `.is_calibrated: bool`
  - `DirectHomographyController(servo_cfg, calibrator=None, lost_timeout_s=0.5)`

- [ ] **Step 1: Write the failing test in `tests/test_m1_vision_control.py`**

```python
import numpy as np

from embed_tracker.controllers.direct import DirectHomographyController
from embed_tracker.controllers.homography import TurretCalibrator
from embed_tracker.core.config import DEFAULT_CONFIG
from embed_tracker.core.types import TurretPose
from embed_tracker.detectors.tennis_ball import TennisBallDetector
from embed_tracker.estimators.passthrough import PassThroughEstimator
from embed_tracker.sources.synthetic import SyntheticSource


def test_tennis_ball_detector_finds_ball_in_synthetic_frame():
    src = SyntheticSource(width=320, height=240, max_frames=1, trajectory="static", ball_radius=16)
    src.start()
    pkt = src.read()
    src.stop()

    det = TennisBallDetector().detect(pkt)
    assert det is not None
    assert abs(det.u - 0.65) < 0.03
    assert abs(det.v - 0.35) < 0.03


def test_calibrator_handles_collinear_points_safely():
    cal = TurretCalibrator([
        {"u": 0.1, "v": 0.5, "pan": 70.0, "tilt": 90.0},
        {"u": 0.3, "v": 0.5, "pan": 80.0, "tilt": 90.0},
        {"u": 0.6, "v": 0.5, "pan": 100.0, "tilt": 90.0},
        {"u": 0.9, "v": 0.5, "pan": 110.0, "tilt": 90.0},
    ])
    assert cal.is_calibrated is False
    pan, tilt = cal.predict(0.5, 0.5, DEFAULT_CONFIG["servo"])
    assert 60.0 <= pan <= 120.0
    assert 60.0 <= tilt <= 120.0


def test_direct_controller_turns_laser_off_after_lost_timeout():
    est = PassThroughEstimator()
    ctrl = DirectHomographyController(DEFAULT_CONFIG["servo"], lost_timeout_s=0.2)
    pose = TurretPose(90.0, 90.0, False)

    state_miss = est.update(None, timestamp_ns=1_000_000_000)
    cmd1 = ctrl.compute(state_miss, pose, dt=0.03)
    assert cmd1.laser_on is False

    state_hit = est.update(
        TennisBallDetector().detect(
            type("F", (), {"image": np.zeros((10, 10, 3), dtype=np.uint8), "width": 10, "height": 10})()
        ),
        timestamp_ns=1_100_000_000,
    )
    assert state_hit.visible is False
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m1_vision_control.py -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `tennis_ball.py`, `passthrough.py`, `homography.py`, and `direct.py`**

Create `src/embed_tracker/detectors/__init__.py`, `src/embed_tracker/estimators/__init__.py`, `src/embed_tracker/controllers/__init__.py`.

Create `src/embed_tracker/detectors/tennis_ball.py`:
```python
"""HSV + circularity tennis ball TargetDetector."""

import math
import cv2
import numpy as np
from embed_tracker.core.interfaces import TargetDetector
from embed_tracker.core.types import Detection, FramePacket


class TennisBallDetector(TargetDetector):
    def __init__(
        self,
        h_min: int = 22,
        h_max: int = 58,
        s_min: int = 75,
        s_max: int = 255,
        v_min: int = 60,
        v_max: int = 255,
        min_radius_px: float = 6.0,
        min_circularity: float = 0.45,
        use_roi: bool = False,
    ):
        self.lower = np.array([h_min, s_min, v_min], dtype=np.uint8)
        self.upper = np.array([h_max, s_max, v_max], dtype=np.uint8)
        self.min_radius_px = float(min_radius_px)
        self.min_circularity = float(min_circularity)
        self.use_roi = bool(use_roi)
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def _detect_in_region(
        self,
        bgr: np.ndarray,
        offset_x: int,
        offset_y: int,
        full_w: int,
        full_h: int,
    ) -> Detection | None:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        best_score = -1.0
        best_det: Detection | None = None
        min_area = math.pi * (self.min_radius_px ** 2)

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_area:
                continue
            perim = cv2.arcLength(cnt, True)
            if perim <= 1e-6:
                continue
            circularity = (4.0 * math.pi * area) / (perim * perim)
            if circularity < self.min_circularity:
                continue
            (cx, cy), radius = cv2.minEnclosingCircle(cnt)
            if radius < self.min_radius_px:
                continue
            score = area * min(1.0, circularity)
            if score > best_score:
                best_score = score
                x, y, bw, bh = cv2.boundingRect(cnt)
                abs_cx = float(cx + offset_x)
                abs_cy = float(cy + offset_y)
                best_det = Detection(
                    u=max(0.0, min(1.0, abs_cx / max(1, full_w))),
                    v=max(0.0, min(1.0, abs_cy / max(1, full_h))),
                    radius_px=float(radius),
                    confidence=float(min(1.0, circularity)),
                    bbox=(int(x + offset_x), int(y + offset_y), int(bw), int(bh)),
                )
        return best_det

    def detect(
        self,
        frame: FramePacket,
        roi_hint: tuple[int, int, int, int] | None = None,
    ) -> Detection | None:
        return self._detect_in_region(frame.image, 0, 0, frame.width, frame.height)
```

Create `src/embed_tracker/estimators/passthrough.py`:
```python
"""Pass-through StateEstimator (baseline without filtering)."""

from embed_tracker.core.interfaces import StateEstimator
from embed_tracker.core.types import Detection, TargetState


class PassThroughEstimator(StateEstimator):
    def __init__(self):
        self._last_u = 0.5
        self._last_v = 0.5

    def reset(self) -> None:
        self._last_u = 0.5
        self._last_v = 0.5

    def update(self, detection: Detection | None, timestamp_ns: int) -> TargetState:
        if detection is None:
            return TargetState(
                u=self._last_u,
                v=self._last_v,
                vu=0.0,
                vv=0.0,
                visible=False,
                confidence=0.0,
                timestamp_ns=timestamp_ns,
            )
        self._last_u = detection.u
        self._last_v = detection.v
        return TargetState(
            u=detection.u,
            v=detection.v,
            vu=0.0,
            vv=0.0,
            visible=True,
            confidence=detection.confidence,
            timestamp_ns=timestamp_ns,
        )
```

Create `src/embed_tracker/controllers/homography.py`:
```python
"""Normalized image (u, v) -> turret (pan_deg, tilt_deg) Homography calibrator."""

from typing import Any
import cv2
import numpy as np
from embed_tracker.actuators.mock import clamp_angle


class TurretCalibrator:
    def __init__(self, points: list[dict[str, Any]] | None = None):
        self.points: list[dict[str, float]] = []
        self.homography: np.ndarray | None = None
        if points:
            self.set_points(points)

    def set_points(self, points: list[dict[str, Any]]) -> None:
        self.points = [
            {
                "u": float(p["u"]),
                "v": float(p["v"]),
                "pan": float(p["pan"]),
                "tilt": float(p["tilt"]),
            }
            for p in points
        ]
        self._fit()

    def upsert_point(self, u: float, v: float, pan: float, tilt: float, tol_deg: float = 0.5) -> None:
        for p in self.points:
            if abs(p["pan"] - pan) <= tol_deg and abs(p["tilt"] - tilt) <= tol_deg:
                p["u"], p["v"], p["pan"], p["tilt"] = float(u), float(v), float(pan), float(tilt)
                self._fit()
                return
        self.points.append({"u": float(u), "v": float(v), "pan": float(pan), "tilt": float(tilt)})
        self._fit()

    def _fit(self) -> None:
        self.homography = None
        if len(self.points) < 4:
            return
        src = np.array([[p["u"], p["v"]] for p in self.points], dtype=np.float64)
        dst = np.array([[p["pan"], p["tilt"]] for p in self.points], dtype=np.float64)
        if np.ptp(src[:, 0]) < 1e-3 or np.ptp(src[:, 1]) < 1e-3:
            return
        method = cv2.RANSAC if len(self.points) >= 6 else 0
        H, _ = cv2.findHomography(src, dst, method, 2.0)
        if H is not None and np.isfinite(H).all():
            self.homography = H

    @property
    def is_calibrated(self) -> bool:
        return self.homography is not None

    def predict(self, u: float, v: float, servo_cfg: dict[str, Any]) -> tuple[float, float]:
        u_c = max(0.0, min(1.0, float(u)))
        v_c = max(0.0, min(1.0, float(v)))
        if self.homography is not None:
            pts = np.array([[[u_c, v_c]]], dtype=np.float64)
            mapped = cv2.perspectiveTransform(pts, self.homography)[0][0]
            if np.isfinite(mapped).all():
                pan = clamp_angle(float(mapped[0]), servo_cfg["pan_min"], servo_cfg["pan_max"])
                tilt = clamp_angle(float(mapped[1]), servo_cfg["tilt_min"], servo_cfg["tilt_max"])
                return pan, tilt

        # Safe linear fallback around configured center when uncalibrated
        pan_span = float(servo_cfg["pan_max"]) - float(servo_cfg["pan_min"])
        tilt_span = float(servo_cfg["tilt_max"]) - float(servo_cfg["tilt_min"])
        pan = float(servo_cfg["pan_center"]) + (u_c - 0.5) * pan_span * 0.8
        tilt = float(servo_cfg["tilt_center"]) + (0.5 - v_c) * tilt_span * 0.8
        return (
            clamp_angle(pan, servo_cfg["pan_min"], servo_cfg["pan_max"]),
            clamp_angle(tilt, servo_cfg["tilt_min"], servo_cfg["tilt_max"]),
        )
```

Create `src/embed_tracker/controllers/direct.py`:
```python
"""Direct unsmoothed Homography TurretController (M1 baseline)."""

from typing import Any
from embed_tracker.controllers.homography import TurretCalibrator
from embed_tracker.core.interfaces import TurretController
from embed_tracker.core.types import TargetState, TurretCommand, TurretPose


class DirectHomographyController(TurretController):
    def __init__(
        self,
        servo_cfg: dict[str, Any],
        calibrator: TurretCalibrator | None = None,
        lost_timeout_s: float = 0.5,
    ):
        self.servo_cfg = dict(servo_cfg)
        self.calibrator = calibrator or TurretCalibrator()
        self.lost_timeout_s = float(lost_timeout_s)
        self._last_seen_ns: int | None = None

    def compute(
        self,
        state: TargetState,
        current_pose: TurretPose,
        dt: float,
    ) -> TurretCommand:
        if state.visible:
            self._last_seen_ns = state.timestamp_ns
            pan, tilt = self.calibrator.predict(state.u, state.v, self.servo_cfg)
            return TurretCommand(pan_deg=pan, tilt_deg=tilt, laser_on=True, reason="track_direct")

        if self._last_seen_ns is None or (state.timestamp_ns - self._last_seen_ns) / 1e9 > self.lost_timeout_s:
            return TurretCommand(
                pan_deg=current_pose.pan_deg,
                tilt_deg=current_pose.tilt_deg,
                laser_on=False,
                reason="lost_timeout",
            )
        return TurretCommand(
            pan_deg=current_pose.pan_deg,
            tilt_deg=current_pose.tilt_deg,
            laser_on=False,
            reason="hold_brief_miss",
        )
```

- [ ] **Step 4: Run tests and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m1_vision_control.py -v`
Expected: PASS (3 passed).

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/detectors/__init__.py src/embed_tracker/detectors/tennis_ball.py src/embed_tracker/estimators/__init__.py src/embed_tracker/estimators/passthrough.py src/embed_tracker/controllers/__init__.py src/embed_tracker/controllers/homography.py src/embed_tracker/controllers/direct.py tests/test_m1_vision_control.py
git commit -m "feat(m1): add baseline tennis ball detector, passthrough estimator, and direct controller"
```

---

### Task 5: `ComponentRegistry` & `PipelineRunner` with Metrics & Fail-Safe Cleanup

**Files:**
- Create: `src/embed_tracker/core/registry.py`
- Create: `src/embed_tracker/core/runner.py`
- Test: `tests/test_pipeline_runner.py`

**Interfaces:**
- Consumes: `core/config.py`, `core/interfaces.py`, `core/types.py`, sources/detectors/estimators/controllers/actuators
- Produces:
  - `ComponentRegistry` (`register_source`, `register_detector`, `register_estimator`, `register_controller`, `register_actuator`, `build_pipeline(cfg)`)
  - `build_default_registry() -> ComponentRegistry`
  - `PipelineRunner(source, detector, estimator, controller, actuator, control_hz=30.0, metrics_path=None, armed=False, preview_callback=None)` with `.run(max_frames=None, duration_s=None) -> list[CycleMetrics]`

- [ ] **Step 1: Write the failing test in `tests/test_pipeline_runner.py`**

```python
import json
from embed_tracker.core.config import load_config
from embed_tracker.core.registry import build_default_registry
from embed_tracker.core.runner import PipelineRunner


def test_pipeline_runner_executes_and_guarantees_cleanup_on_error(tmp_path):
    cfg = load_config()
    cfg["pipeline"]["source"] = {"type": "synthetic", "params": {"width": 320, "height": 240, "max_frames": 5}}
    cfg["pipeline"]["actuator"] = {"type": "mock", "params": {}}
    reg = build_default_registry()
    source, detector, estimator, controller, actuator = reg.build_pipeline(cfg)

    metrics_file = tmp_path / "run.jsonl"
    runner = PipelineRunner(
        source=source,
        detector=detector,
        estimator=estimator,
        controller=controller,
        actuator=actuator,
        control_hz=120.0,
        metrics_path=metrics_file,
        armed=True,
    )
    records = runner.run()
    assert len(records) == 5
    assert actuator.released is True
    assert actuator.current_pose.laser_on is False
    lines = [json.loads(line) for line in metrics_file.read_text().splitlines()]
    assert len(lines) == 5
    assert lines[0]["e2e_ms"] >= 0.0
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_pipeline_runner.py -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `registry.py` and `runner.py`**

Create `src/embed_tracker/core/registry.py`:
```python
"""Plugin registry assembling 5-stage tracking pipelines from config."""

from typing import Any, Callable
from embed_tracker.actuators.mock import MockActuator
from embed_tracker.actuators.pca9685_laser import PCA9685LaserActuator
from embed_tracker.controllers.direct import DirectHomographyController
from embed_tracker.controllers.homography import TurretCalibrator
from embed_tracker.detectors.tennis_ball import TennisBallDetector
from embed_tracker.estimators.passthrough import PassThroughEstimator
from embed_tracker.sources.picamera2_src import PiCamera2Source
from embed_tracker.sources.synthetic import SyntheticSource
from embed_tracker.sources.video_file import VideoFileSource


class ComponentRegistry:
    def __init__(self):
        self._sources: dict[str, Callable[..., Any]] = {}
        self._detectors: dict[str, Callable[..., Any]] = {}
        self._estimators: dict[str, Callable[..., Any]] = {}
        self._controllers: dict[str, Callable[..., Any]] = {}
        self._actuators: dict[str, Callable[..., Any]] = {}

    def register_source(self, name: str, factory: Callable[..., Any]) -> None:
        self._sources[name] = factory

    def register_detector(self, name: str, factory: Callable[..., Any]) -> None:
        self._detectors[name] = factory

    def register_estimator(self, name: str, factory: Callable[..., Any]) -> None:
        self._estimators[name] = factory

    def register_controller(self, name: str, factory: Callable[..., Any]) -> None:
        self._controllers[name] = factory

    def register_actuator(self, name: str, factory: Callable[..., Any]) -> None:
        self._actuators[name] = factory

    def _get(self, table: dict[str, Callable[..., Any]], kind: str, name: str) -> Callable[..., Any]:
        if name not in table:
            raise KeyError(f"Unknown {kind} plugin '{name}'. Registered: {sorted(table)}")
        return table[name]

    def build_pipeline(self, cfg: dict[str, Any]) -> tuple[Any, Any, Any, Any, Any]:
        pipe = cfg["pipeline"]
        src_spec = pipe["source"]
        det_spec = pipe["detector"]
        est_spec = pipe["estimator"]
        ctl_spec = pipe["controller"]
        act_spec = pipe["actuator"]

        calibrator = TurretCalibrator(cfg.get("calibration", {}).get("points", []))
        lost_timeout = float(cfg["tracking"]["lost_timeout_s"])

        source = self._get(self._sources, "source", src_spec["type"])(**src_spec.get("params", {}))
        detector = self._get(self._detectors, "detector", det_spec["type"])(**det_spec.get("params", {}))
        estimator = self._get(self._estimators, "estimator", est_spec["type"])(**est_spec.get("params", {}))
        controller = self._get(self._controllers, "controller", ctl_spec["type"])(
            servo_cfg=cfg["servo"],
            calibrator=calibrator,
            lost_timeout_s=lost_timeout,
            **ctl_spec.get("params", {}),
        )
        actuator = self._get(self._actuators, "actuator", act_spec["type"])(
            cfg=cfg,
            **act_spec.get("params", {}),
        )
        return source, detector, estimator, controller, actuator


def build_default_registry() -> ComponentRegistry:
    reg = ComponentRegistry()
    reg.register_source("synthetic", SyntheticSource)
    reg.register_source("video_file", VideoFileSource)
    reg.register_source("picamera2", PiCamera2Source)

    reg.register_detector("tennis_ball", TennisBallDetector)
    reg.register_estimator("passthrough", PassThroughEstimator)
    reg.register_controller("direct_homography", DirectHomographyController)

    reg.register_actuator("mock", lambda cfg, **kw: MockActuator(cfg["servo"]))
    reg.register_actuator(
        "pca9685_laser",
        lambda cfg, **kw: PCA9685LaserActuator(cfg["servo"], cfg["laser"]),
    )
    return reg
```

Create `src/embed_tracker/core/runner.py`:
```python
"""Main tracking pipeline runner with timing, RSS profiling, and fail-safe cleanup."""

import json
import resource
import time
from pathlib import Path
from typing import Any, Callable
from embed_tracker.core.interfaces import (
    FrameSource,
    StateEstimator,
    TargetDetector,
    TurretActuator,
    TurretController,
)
from embed_tracker.core.types import CycleMetrics, Detection, FramePacket


def _rss_mb() -> float:
    # ru_maxrss is KiB on Linux
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0


def _compute_roi_hint(det: Detection | None, width: int, height: int, scale: float = 2.6) -> tuple[int, int, int, int] | None:
    if det is None:
        return None
    _, _, bw, bh = det.bbox
    half = max(32, int(max(bw, bh) * scale * 0.5))
    cx = int(det.u * width)
    cy = int(det.v * height)
    x0 = max(0, cx - half)
    y0 = max(0, cy - half)
    x1 = min(width, cx + half)
    y1 = min(height, cy + half)
    if x1 <= x0 or y1 <= y0:
        return None
    return (x0, y0, x1 - x0, y1 - y0)


class PipelineRunner:
    def __init__(
        self,
        source: FrameSource,
        detector: TargetDetector,
        estimator: StateEstimator,
        controller: TurretController,
        actuator: TurretActuator,
        control_hz: float = 30.0,
        metrics_path: str | Path | None = None,
        armed: bool = False,
        preview_callback: Callable[[FramePacket, Detection | None, tuple[int, int, int, int] | None, Any], None] | None = None,
    ):
        self.source = source
        self.detector = detector
        self.estimator = estimator
        self.controller = controller
        self.actuator = actuator
        self.control_hz = max(1.0, float(control_hz))
        self.metrics_path = Path(metrics_path) if metrics_path else None
        self.armed = bool(armed)
        self.preview_callback = preview_callback
        self._stop_requested = False

    def request_stop(self) -> None:
        self._stop_requested = True

    def run(self, max_frames: int | None = None, duration_s: float | None = None) -> list[CycleMetrics]:
        records: list[CycleMetrics] = []
        period_s = 1.0 / self.control_hz
        metrics_file = None
        last_det: Detection | None = None

        self.actuator.initialize()
        self.actuator.set_armed(self.armed)
        self.estimator.reset()
        self.source.start()

        try:
            if self.metrics_path is not None:
                self.metrics_path.parent.mkdir(parents=True, exist_ok=True)
                metrics_file = self.metrics_path.open("w", encoding="utf-8")

            start_t = time.monotonic()
            prev_tick = start_t
            pose = getattr(self.actuator, "current_pose", None)

            while not self._stop_requested:
                if max_frames is not None and len(records) >= max_frames:
                    break
                if duration_s is not None and (time.monotonic() - start_t) >= duration_s:
                    break

                t0 = time.monotonic_ns()
                pkt = self.source.read(timeout_s=0.5)
                if pkt is None:
                    break
                t1 = time.monotonic_ns()

                roi_hint = _compute_roi_hint(last_det, pkt.width, pkt.height)
                det = self.detector.detect(pkt, roi_hint=roi_hint)
                last_det = det
                t2 = time.monotonic_ns()

                now_s = time.monotonic()
                dt = max(1e-4, now_s - prev_tick)
                prev_tick = now_s

                state = self.estimator.update(det, pkt.timestamp_ns)
                if pose is None:
                    from embed_tracker.core.types import TurretPose
                    pose = TurretPose(90.0, 90.0, False)
                prev_pan, prev_tilt = pose.pan_deg, pose.tilt_deg
                cmd = self.controller.compute(state, pose, dt)
                pose = self.actuator.apply(cmd)
                t3 = time.monotonic_ns()

                if self.preview_callback is not None:
                    self.preview_callback(pkt, det, roi_hint, cmd)

                delta = abs(pose.pan_deg - prev_pan) + abs(pose.tilt_deg - prev_tilt)
                metric = CycleMetrics(
                    frame_id=pkt.frame_id,
                    capture_ms=(t1 - t0) / 1e6,
                    detect_ms=(t2 - t1) / 1e6,
                    control_ms=(t3 - t2) / 1e6,
                    e2e_ms=(t3 - pkt.timestamp_ns) / 1e6,
                    rss_mb=_rss_mb(),
                    target_u=det.u if det else None,
                    target_v=det.v if det else None,
                    pan_deg=pose.pan_deg,
                    tilt_deg=pose.tilt_deg,
                    servo_delta_deg=delta,
                    laser_on=pose.laser_on,
                )
                records.append(metric)
                if metrics_file is not None:
                    metrics_file.write(json.dumps(metric.to_dict()) + "\n")

                elapsed = time.monotonic() - now_s
                if elapsed < period_s:
                    time.sleep(period_s - elapsed)
        finally:
            if metrics_file is not None:
                metrics_file.close()
            try:
                self.source.stop()
            finally:
                self.actuator.emergency_stop()

        return records
```

- [ ] **Step 4: Run tests and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_pipeline_runner.py -v`
Expected: PASS (1 passed).

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/core/registry.py src/embed_tracker/core/runner.py tests/test_pipeline_runner.py
git commit -m "feat(core): add ComponentRegistry and PipelineRunner with cycle metrics and fail-safe cleanup"
```

---

### Task 6: Onboard Pi CLI (`pi_cli.py`) — Servo Control, JSON-line Session, and Track Command

**Files:**
- Create: `src/embed_tracker/cli/__init__.py`
- Create: `src/embed_tracker/cli/pi_cli.py`
- Test: `tests/test_pi_cli.py`

**Interfaces:**
- Consumes: `load_config`, `build_default_registry`, `PipelineRunner`, `MockActuator`, `PCA9685LaserActuator`, `TurretCommand`
- Produces:
  - `run_session_stream(stdin, stdout, actuator, servo_cfg) -> None` (JSON-line protocol: `set`, `center`, `laser`, `release`, `status`, `quit`)
  - `main(argv=None) -> int` supporting `servo set|move|center|sweep|release|status`, `session`, `track`

- [ ] **Step 1: Write the failing test in `tests/test_pi_cli.py`**

```python
import io
import json
from embed_tracker.actuators.mock import MockActuator
from embed_tracker.cli.pi_cli import run_session_stream
from embed_tracker.core.config import DEFAULT_CONFIG


def test_json_session_handles_valid_commands_rejects_nan_and_cleans_up_on_eof():
    act = MockActuator(DEFAULT_CONFIG["servo"])
    act.initialize()
    stdin = io.StringIO(
        '{"cmd":"set","pan":95.0,"tilt":85.0}\n'
        '{"cmd":"set","pan":NaN,"tilt":90.0}\n'
        '{"cmd":"laser","armed":true,"on":true}\n'
        '{"cmd":"status"}\n'
    )
    stdout = io.StringIO()

    run_session_stream(stdin, stdout, act, DEFAULT_CONFIG["servo"])

    lines = [json.loads(x) for x in stdout.getvalue().splitlines()]
    assert lines[0]["ok"] is True and lines[0]["pan"] == 95.0
    assert lines[1]["ok"] is False
    assert lines[2]["ok"] is True and lines[2]["laser_on"] is True
    assert lines[3]["ok"] is True
    # EOF cleanup guarantees emergency_stop
    assert act.released is True
    assert act.current_pose.laser_on is False
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_pi_cli.py -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `src/embed_tracker/cli/pi_cli.py`**

Create `src/embed_tracker/cli/__init__.py`.

Create `src/embed_tracker/cli/pi_cli.py`:
```python
"""Onboard Raspberry Pi CLI for servo control, JSON-line session, and tracking."""

import argparse
import json
import signal
import sys
import time
from typing import Any, TextIO
from embed_tracker.actuators.mock import MockActuator
from embed_tracker.actuators.pca9685_laser import PCA9685LaserActuator
from embed_tracker.core.config import load_config
from embed_tracker.core.interfaces import TurretActuator
from embed_tracker.core.registry import build_default_registry
from embed_tracker.core.runner import PipelineRunner
from embed_tracker.core.types import TurretCommand


def _build_actuator(cfg: dict[str, Any], mock: bool = False) -> TurretActuator:
    if mock:
        return MockActuator(cfg["servo"])
    return PCA9685LaserActuator(cfg["servo"], cfg["laser"])


def run_session_stream(
    stdin: TextIO,
    stdout: TextIO,
    actuator: TurretActuator,
    servo_cfg: dict[str, Any],
) -> None:
    try:
        for raw in stdin:
            line = raw.strip()
            if not line:
                continue
            try:
                req = json.loads(line, parse_constant=lambda c: (_ for _ in ()).throw(ValueError(f"Invalid constant: {c}")))
                cmd = req.get("cmd")
                if cmd == "set":
                    pose = actuator.apply(
                        TurretCommand(
                            pan_deg=float(req["pan"]),
                            tilt_deg=float(req["tilt"]),
                            laser_on=actuator.current_pose.laser_on,  # type: ignore[attr-defined]
                            reason="session_set",
                        )
                    )
                    resp = {"ok": True, "pan": pose.pan_deg, "tilt": pose.tilt_deg, "laser_on": pose.laser_on}
                elif cmd == "center":
                    pose = actuator.apply(
                        TurretCommand(
                            pan_deg=float(servo_cfg["pan_center"]),
                            tilt_deg=float(servo_cfg["tilt_center"]),
                            laser_on=False,
                            reason="session_center",
                        )
                    )
                    resp = {"ok": True, "pan": pose.pan_deg, "tilt": pose.tilt_deg, "laser_on": pose.laser_on}
                elif cmd == "laser":
                    armed = bool(req.get("armed", False))
                    on = bool(req.get("on", False))
                    actuator.set_armed(armed)
                    pose = actuator.apply(
                        TurretCommand(
                            pan_deg=actuator.current_pose.pan_deg,  # type: ignore[attr-defined]
                            tilt_deg=actuator.current_pose.tilt_deg,  # type: ignore[attr-defined]
                            laser_on=on,
                            reason="session_laser",
                        )
                    )
                    resp = {"ok": True, "pan": pose.pan_deg, "tilt": pose.tilt_deg, "laser_on": pose.laser_on}
                elif cmd == "release":
                    actuator.release()
                    resp = {"ok": True, "released": True}
                elif cmd == "status":
                    p = actuator.current_pose  # type: ignore[attr-defined]
                    resp = {"ok": True, "pan": p.pan_deg, "tilt": p.tilt_deg, "laser_on": p.laser_on}
                elif cmd == "quit":
                    stdout.write(json.dumps({"ok": True, "quit": True}) + "\n")
                    stdout.flush()
                    break
                else:
                    resp = {"ok": False, "error": f"Unknown cmd: {cmd}"}
            except Exception as exc:
                resp = {"ok": False, "error": str(exc)}
            stdout.write(json.dumps(resp) + "\n")
            stdout.flush()
    finally:
        actuator.emergency_stop()


def _handle_servo(args: argparse.Namespace, cfg: dict[str, Any]) -> int:
    act = _build_actuator(cfg, mock=args.mock)
    act.initialize()
    try:
        sc = cfg["servo"]
        if args.servo_cmd == "set":
            pose = act.apply(TurretCommand(args.pan, args.tilt, False, "cli_set"))
            print(json.dumps({"pan": pose.pan_deg, "tilt": pose.tilt_deg}))
        elif args.servo_cmd == "center":
            pose = act.apply(TurretCommand(sc["pan_center"], sc["tilt_center"], False, "cli_center"))
            print(json.dumps({"pan": pose.pan_deg, "tilt": pose.tilt_deg}))
        elif args.servo_cmd == "move":
            steps = max(1, int(args.duration / 0.02))
            p0 = float(sc["pan_center"])
            t0 = float(sc["tilt_center"])
            for i in range(1, steps + 1):
                alpha = i / steps
                act.apply(TurretCommand(p0 + (args.pan - p0) * alpha, t0 + (args.tilt - t0) * alpha, False, "cli_move"))
                time.sleep(0.02)
            print(json.dumps({"pan": act.current_pose.pan_deg, "tilt": act.current_pose.tilt_deg}))  # type: ignore[attr-defined]
        elif args.servo_cmd == "sweep":
            for pan in (sc["pan_center"], sc["pan_min"], sc["pan_max"], sc["pan_center"]):
                act.apply(TurretCommand(pan, sc["tilt_center"], False, "cli_sweep"))
                time.sleep(0.4)
            print(json.dumps({"swept": True}))
        elif args.servo_cmd == "release":
            act.release()
            print(json.dumps({"released": True}))
        elif args.servo_cmd == "status":
            p = act.current_pose  # type: ignore[attr-defined]
            print(json.dumps({"pan": p.pan_deg, "tilt": p.tilt_deg, "laser_on": p.laser_on}))
    finally:
        if not getattr(args, "keep_hold", False):
            act.emergency_stop()
    return 0


def _handle_track(args: argparse.Namespace, cfg: dict[str, Any]) -> int:
    reg = build_default_registry()
    source, detector, estimator, controller, actuator = reg.build_pipeline(cfg)
    runner = PipelineRunner(
        source=source,
        detector=detector,
        estimator=estimator,
        controller=controller,
        actuator=actuator,
        control_hz=float(cfg["tracking"]["control_hz"]),
        metrics_path=args.metrics_out,
        armed=bool(args.armed),
    )

    def _sig_handler(signum: int, frame: Any) -> None:
        runner.request_stop()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    records = runner.run(max_frames=args.max_frames, duration_s=args.duration)
    print(json.dumps({"frames": len(records), "metrics_out": args.metrics_out}))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="embed-tracker-pi")
    parser.add_argument("--config", default=None)
    parser.add_argument("--mock", action="store_true")
    sub = parser.add_subparsers(dest="command", required=True)

    servo_p = sub.add_parser("servo")
    servo_p.add_argument("--keep-hold", action="store_true")
    servo_sub = servo_p.add_subparsers(dest="servo_cmd", required=True)
    p_set = servo_sub.add_parser("set")
    p_set.add_argument("pan", type=float)
    p_set.add_argument("tilt", type=float)
    p_move = servo_sub.add_parser("move")
    p_move.add_argument("pan", type=float)
    p_move.add_argument("tilt", type=float)
    p_move.add_argument("--duration", type=float, default=0.5)
    servo_sub.add_parser("center")
    servo_sub.add_parser("sweep")
    servo_sub.add_parser("release")
    servo_sub.add_parser("status")

    sub.add_parser("session")

    track_p = sub.add_parser("track")
    track_p.add_argument("--armed", action="store_true")
    track_p.add_argument("--duration", type=float, default=None)
    track_p.add_argument("--max-frames", type=int, default=None)
    track_p.add_argument("--metrics-out", default="results/latest.jsonl")

    args = parser.parse_args(argv)
    cfg = load_config(args.config)
    if args.command == "servo":
        return _handle_servo(args, cfg)
    if args.command == "session":
        act = _build_actuator(cfg, mock=args.mock)
        act.initialize()
        run_session_stream(sys.stdin, sys.stdout, act, cfg["servo"])
        return 0
    if args.command == "track":
        return _handle_track(args, cfg)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
```

- [ ] **Step 4: Run tests and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_pi_cli.py -v`
Expected: PASS (1 passed).

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/cli/__init__.py src/embed_tracker/cli/pi_cli.py tests/test_pi_cli.py
git commit -m "feat(cli): add onboard Raspberry Pi CLI and JSON-line servo session"
```

---

### Task 7: Local SSH Remote Client (`ssh_remote`), Benchmark Reporter (`bench/report.py`), and M1 Milestone Verification

**Files:**
- Create: `src/embed_tracker/bench/__init__.py`
- Create: `src/embed_tracker/bench/report.py`
- Create: `src/embed_tracker/ssh_remote/__init__.py`
- Create: `src/embed_tracker/ssh_remote/client.py`
- Create: `src/embed_tracker/ssh_remote/cli.py`
- Test: `tests/test_ssh_remote_and_bench.py`

**Interfaces:**
- Consumes: `CycleMetrics` JSONL files, stdlib `subprocess`, `json`, `statistics`
- Produces:
  - `summarize_run(jsonl_path: Path) -> dict[str, float]` (`frames`, `fps`, `e2e_p50_ms`, `e2e_p95_ms`, `detect_p50_ms`, `rss_max_mb`, `jitter_deg_std`)
  - `compare_runs(path_a: Path, path_b: Path) -> str`
  - `RemotePiClient(host="lan-pi", remote_dir="~/embed-tracker", runner=subprocess.run)`
  - `RemoteServoSession(host="lan-pi", remote_dir="~/embed-tracker")` (context manager with `.set_angles(pan, tilt)`, `.center()`, `.set_laser(armed, on)`, `.close()`)
  - `embed-tracker` CLI (`deploy`, `servo ...`, `track ...`, `bench ...`)

- [ ] **Step 1: Write the failing test in `tests/test_ssh_remote_and_bench.py`**

```python
import json
from types import SimpleNamespace
from embed_tracker.bench.report import compare_runs, summarize_run
from embed_tracker.ssh_remote.client import RemotePiClient


def test_bench_summarize_and_compare_runs(tmp_path):
    run_a = tmp_path / "m1.jsonl"
    run_b = tmp_path / "m3.jsonl"
    run_a.write_text("\n".join([
        json.dumps({"e2e_ms": 40.0, "detect_ms": 22.0, "rss_mb": 120.0, "servo_delta_deg": 2.5}),
        json.dumps({"e2e_ms": 50.0, "detect_ms": 24.0, "rss_mb": 122.0, "servo_delta_deg": 0.2}),
    ]) + "\n")
    run_b.write_text("\n".join([
        json.dumps({"e2e_ms": 15.0, "detect_ms": 6.0, "rss_mb": 95.0, "servo_delta_deg": 0.4}),
        json.dumps({"e2e_ms": 18.0, "detect_ms": 7.0, "rss_mb": 95.5, "servo_delta_deg": 0.3}),
    ]) + "\n")

    sa = summarize_run(run_a)
    assert sa["frames"] == 2
    assert sa["rss_max_mb"] == 122.0
    table = compare_runs(run_a, run_b)
    assert "e2e_p50_ms" in table and "rss_max_mb" in table


def test_remote_pi_client_builds_rsync_and_ssh_commands():
    calls = []

    def fake_run(cmd, **kwargs):
        calls.append(cmd)
        return SimpleNamespace(returncode=0, stdout='{"ok":true}', stderr="")

    client = RemotePiClient(host="lan-pi", remote_dir="~/embed-tracker", runner=fake_run)
    client.deploy(local_dir="/tmp/proj")
    client.servo_set(92.0, 88.0)

    assert calls[0][0] == "rsync"
    assert "lan-pi:~/embed-tracker/" in calls[0][-1]
    assert calls[1][:2] == ["ssh", "lan-pi"]
    assert "servo set 92.0 88.0" in calls[1][-1]
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_ssh_remote_and_bench.py -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `bench/report.py`, `ssh_remote/client.py`, and `ssh_remote/cli.py`**

Create `src/embed_tracker/bench/__init__.py` and `src/embed_tracker/ssh_remote/__init__.py`.

Create `src/embed_tracker/bench/report.py`:
```python
"""Summarize and compare JSONL benchmark runs."""

import json
import math
import statistics
from pathlib import Path


def _percentile(sorted_vals: list[float], pct: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = min(len(sorted_vals) - 1, max(0, int(math.ceil((pct / 100.0) * len(sorted_vals)) - 1)))
    return sorted_vals[idx]


def summarize_run(jsonl_path: str | Path) -> dict[str, float]:
    rows = [json.loads(line) for line in Path(jsonl_path).read_text(encoding="utf-8").splitlines() if line.strip()]
    if not rows:
        raise ValueError(f"Empty metrics file: {jsonl_path}")

    e2e = sorted(float(r["e2e_ms"]) for r in rows)
    det = sorted(float(r["detect_ms"]) for r in rows)
    rss = [float(r["rss_mb"]) for r in rows]
    deltas = [float(r["servo_delta_deg"]) for r in rows]
    mean_e2e = statistics.fmean(e2e)
    return {
        "frames": float(len(rows)),
        "fps_est": 1000.0 / mean_e2e if mean_e2e > 0 else 0.0,
        "e2e_p50_ms": _percentile(e2e, 50.0),
        "e2e_p95_ms": _percentile(e2e, 95.0),
        "detect_p50_ms": _percentile(det, 50.0),
        "rss_max_mb": max(rss),
        "jitter_deg_std": statistics.pstdev(deltas) if len(deltas) > 1 else 0.0,
    }


def compare_runs(path_a: str | Path, path_b: str | Path) -> str:
    a = summarize_run(path_a)
    b = summarize_run(path_b)
    lines = [
        f"{'metric':<16} | {'run_a':>10} | {'run_b':>10} | {'delta':>10}",
        "-" * 55,
    ]
    for k in ("frames", "fps_est", "e2e_p50_ms", "e2e_p95_ms", "detect_p50_ms", "rss_max_mb", "jitter_deg_std"):
        va, vb = a[k], b[k]
        lines.append(f"{k:<16} | {va:>10.2f} | {vb:>10.2f} | {vb - va:>+10.2f}")
    return "\n".join(lines)
```

Create `src/embed_tracker/ssh_remote/client.py`:
```python
"""Local PC -> lan-pi SSH deployment, command runner, and persistent JSON-line servo session."""

import json
import math
import shlex
import subprocess
from pathlib import Path
from typing import Any, Callable


class RemotePiClient:
    def __init__(
        self,
        host: str = "lan-pi",
        remote_dir: str = "~/embed-tracker",
        runner: Callable[..., Any] = subprocess.run,
    ):
        self.host = host
        self.remote_dir = remote_dir
        self._runner = runner

    def _validate_angle(self, val: float, name: str) -> float:
        f = float(val)
        if not math.isfinite(f):
            raise ValueError(f"Non-finite {name}: {val}")
        return f

    def deploy(self, local_dir: str | Path = ".") -> None:
        src = str(Path(local_dir).resolve()) + "/"
        cmd = [
            "rsync",
            "-avz",
            "--delete",
            "--exclude", ".git",
            "--exclude", ".venv",
            "--exclude", "__pycache__",
            "--exclude", "results",
            src,
            f"{self.host}:{self.remote_dir}/",
        ]
        res = self._runner(cmd, check=True)
        if getattr(res, "returncode", 0) != 0:
            raise RuntimeError("rsync deploy failed")

    def run_pi_cli(self, pi_args: str) -> str:
        remote_cmd = (
            f"cd {self.remote_dir} && PYTHONPATH=src /usr/bin/python3 -m embed_tracker.cli.pi_cli {pi_args}"
        )
        res = self._runner(["ssh", self.host, remote_cmd], check=True, text=True, capture_output=True)
        return res.stdout

    def fetch_file(self, remote_rel_path: str, local_path: str | Path) -> Path:
        dst = Path(local_path)
        dst.parent.mkdir(parents=True, exist_ok=True)
        self._runner(["scp", f"{self.host}:{self.remote_dir}/{remote_rel_path}", str(dst)], check=True)
        return dst

    def servo_set(self, pan: float, tilt: float) -> str:
        p = self._validate_angle(pan, "pan")
        t = self._validate_angle(tilt, "tilt")
        return self.run_pi_cli(f"servo set {p} {t}")

    def servo_center(self) -> str:
        return self.run_pi_cli("servo center")

    def servo_sweep(self) -> str:
        return self.run_pi_cli("servo sweep")

    def servo_release(self) -> str:
        return self.run_pi_cli("servo release")

    def track(
        self,
        config_rel: str = "configs/baseline.json",
        armed: bool = False,
        duration_s: float | None = None,
        metrics_rel: str = "results/latest.jsonl",
        local_metrics_out: str | Path | None = None,
    ) -> str:
        parts = [
            f"--config {shlex.quote(config_rel)}",
            "track",
            f"--metrics-out {shlex.quote(metrics_rel)}",
        ]
        if armed:
            parts.append("--armed")
        if duration_s is not None:
            parts.append(f"--duration {float(duration_s)}")
        out = self.run_pi_cli(" ".join(parts))
        if local_metrics_out is not None:
            self.fetch_file(metrics_rel, local_metrics_out)
        return out


class RemoteServoSession:
    """Persistent single-SSH-channel JSON-line client for low-latency servo control."""

    def __init__(self, host: str = "lan-pi", remote_dir: str = "~/embed-tracker"):
        self.host = host
        self.remote_dir = remote_dir
        self._proc: subprocess.Popen[str] | None = None

    def __enter__(self) -> "RemoteServoSession":
        self.open()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def open(self) -> None:
        remote_cmd = f"cd {self.remote_dir} && PYTHONPATH=src /usr/bin/python3 -m embed_tracker.cli.pi_cli session"
        self._proc = subprocess.Popen(
            ["ssh", "-T", self.host, remote_cmd],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

    def send(self, payload: dict[str, Any]) -> dict[str, Any]:
        if self._proc is None or self._proc.stdin is None or self._proc.stdout is None:
            raise RuntimeError("RemoteServoSession is not open")
        self._proc.stdin.write(json.dumps(payload, allow_nan=False) + "\n")
        self._proc.stdin.flush()
        line = self._proc.stdout.readline()
        if not line:
            raise EOFError("Remote SSH session closed unexpectedly")
        return json.loads(line)

    def set_angles(self, pan: float, tilt: float) -> dict[str, Any]:
        return self.send({"cmd": "set", "pan": float(pan), "tilt": float(tilt)})

    def center(self) -> dict[str, Any]:
        return self.send({"cmd": "center"})

    def set_laser(self, armed: bool, on: bool) -> dict[str, Any]:
        return self.send({"cmd": "laser", "armed": bool(armed), "on": bool(on)})

    def close(self) -> None:
        if self._proc is not None:
            try:
                if self._proc.stdin and not self._proc.stdin.closed:
                    self._proc.stdin.write(json.dumps({"cmd": "quit"}) + "\n")
                    self._proc.stdin.flush()
                    self._proc.stdin.close()
            except Exception:
                pass
            try:
                self._proc.wait(timeout=3.0)
            except Exception:
                self._proc.terminate()
            self._proc = None
```

Create `src/embed_tracker/ssh_remote/cli.py`:
```python
"""Local PC CLI (`embed-tracker`) controlling lan-pi over SSH."""

import argparse
import json
from embed_tracker.bench.report import compare_runs, summarize_run
from embed_tracker.ssh_remote.client import RemotePiClient


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="embed-tracker")
    parser.add_argument("--host", default="lan-pi")
    parser.add_argument("--remote-dir", default="~/embed-tracker")
    sub = parser.add_subparsers(dest="command", required=True)

    p_dep = sub.add_parser("deploy")
    p_dep.add_argument("--local-dir", default=".")

    p_servo = sub.add_parser("servo")
    servo_sub = p_servo.add_subparsers(dest="servo_cmd", required=True)
    p_set = servo_sub.add_parser("set")
    p_set.add_argument("pan", type=float)
    p_set.add_argument("tilt", type=float)
    servo_sub.add_parser("center")
    servo_sub.add_parser("sweep")
    servo_sub.add_parser("release")

    p_track = sub.add_parser("track")
    p_track.add_argument("--config", default="configs/baseline.json")
    p_track.add_argument("--armed", action="store_true")
    p_track.add_argument("--duration", type=float, default=None)
    p_track.add_argument("--out", default="results/latest.jsonl")

    p_bench = sub.add_parser("bench")
    p_bench.add_argument("run_a")
    p_bench.add_argument("--compare", default=None)

    args = parser.parse_args(argv)
    client = RemotePiClient(host=args.host, remote_dir=args.remote_dir)

    if args.command == "deploy":
        client.deploy(args.local_dir)
        print("deployed")
        return 0
    if args.command == "servo":
        if args.servo_cmd == "set":
            print(client.servo_set(args.pan, args.tilt))
        elif args.servo_cmd == "center":
            print(client.servo_center())
        elif args.servo_cmd == "sweep":
            print(client.servo_sweep())
        elif args.servo_cmd == "release":
            print(client.servo_release())
        return 0
    if args.command == "track":
        print(client.track(config_rel=args.config, armed=args.armed, duration_s=args.duration, local_metrics_out=args.out))
        return 0
    if args.command == "bench":
        if args.compare:
            print(compare_runs(args.run_a, args.compare))
        else:
            print(json.dumps(summarize_run(args.run_a), indent=2))
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
```

- [ ] **Step 4: Run full Milestone 1 test suite and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest -v`
Expected: PASS (all M1 tests green).

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/bench/__init__.py src/embed_tracker/bench/report.py src/embed_tracker/ssh_remote/__init__.py src/embed_tracker/ssh_remote/client.py src/embed_tracker/ssh_remote/cli.py tests/test_ssh_remote_and_bench.py
git commit -m "feat(m1): add SSH remote client/CLI and baseline JSONL benchmark reporter"
```

---

## Milestone 2: 1GB RAM & Vision Speed Optimization

### Task 8: `PiCamera2Source` Drop-Oldest Background Capture Slot

**Files:**
- Modify: `src/embed_tracker/sources/picamera2_src.py`
- Test: `tests/test_m2_optimizations.py`

**Interfaces:**
- Consumes: `PiCamera2Source`
- Produces: `PiCamera2Source(..., drop_oldest=True)` maintaining a 1-slot buffer in a daemon capture thread so `read()` always gets the freshest frame without queue buildup.

- [ ] **Step 1: Write the failing test in `tests/test_m2_optimizations.py`**

```python
import time
import numpy as np
from embed_tracker.sources.picamera2_src import PiCamera2Source


class FakeSlowConsumerPicam:
    def __init__(self):
        self.counter = 0

    def create_video_configuration(self, **kwargs):
        return kwargs

    def configure(self, cfg):
        pass

    def set_controls(self, ctrl):
        pass

    def start(self):
        pass

    def capture_array(self, stream):
        self.counter += 1
        val = min(255, self.counter)
        time.sleep(0.002)
        return np.full((60, 80, 3), val, dtype=np.uint8)

    def stop(self):
        pass

    def close(self):
        pass


def test_picamera2_drop_oldest_returns_latest_frame_without_queue_backlog():
    src = PiCamera2Source(size=(80, 60), fps=120, drop_oldest=True, picam_factory=FakeSlowConsumerPicam)
    src.start()
    time.sleep(0.03)
    pkt1 = src.read(timeout_s=0.5)
    time.sleep(0.03)
    pkt2 = src.read(timeout_s=0.5)
    src.stop()

    assert pkt1 is not None and pkt2 is not None
    assert pkt2.frame_id > pkt1.frame_id + 1  # intermediate frames dropped, zero queue lag
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m2_optimizations.py::test_picamera2_drop_oldest_returns_latest_frame_without_queue_backlog -v`
Expected: FAIL because `pkt2.frame_id == pkt1.frame_id + 1` in synchronous mode.

- [ ] **Step 3: Update `src/embed_tracker/sources/picamera2_src.py` with drop-oldest slot=1 thread**

```python
"""Raspberry Pi Camera V2 FrameSource with optional drop-oldest slot=1 capture thread."""

import threading
import time
from typing import Any
import cv2
from embed_tracker.core.interfaces import FrameSource
from embed_tracker.core.types import FramePacket


class PiCamera2Source(FrameSource):
    def __init__(
        self,
        size: tuple[int, int] = (640, 480),
        fps: int = 30,
        hflip: bool = False,
        vflip: bool = False,
        drop_oldest: bool = False,
        picam_factory: Any = None,
    ):
        self.size = (int(size[0]), int(size[1]))
        self.fps = int(fps)
        self.hflip = bool(hflip)
        self.vflip = bool(vflip)
        self.drop_oldest = bool(drop_oldest)
        self._picam_factory = picam_factory
        self._picam: Any = None
        self._frame_id = 0
        self._cond = threading.Condition()
        self._latest: FramePacket | None = None
        self._running = False
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._picam_factory is None:
            from picamera2 import Picamera2  # type: ignore
            self._picam_factory = Picamera2
        self._picam = self._picam_factory()
        cfg = self._picam.create_video_configuration(
            main={"size": self.size, "format": "RGB888"},
            buffer_count=2,
        )
        self._picam.configure(cfg)
        frame_us = int(1_000_000 / max(1, self.fps))
        self._picam.set_controls({"FrameDurationLimits": (frame_us, frame_us)})
        self._picam.start()
        self._frame_id = 0
        self._latest = None

        if self.drop_oldest:
            self._running = True
            self._thread = threading.Thread(target=self._capture_loop, daemon=True)
            self._thread.start()

    def _capture_once(self) -> FramePacket:
        arr = self._picam.capture_array("main")
        bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
        if self.hflip and self.vflip:
            bgr = cv2.flip(bgr, -1)
        elif self.hflip:
            bgr = cv2.flip(bgr, 1)
        elif self.vflip:
            bgr = cv2.flip(bgr, 0)
        h, w = bgr.shape[:2]
        pkt = FramePacket(
            frame_id=self._frame_id,
            timestamp_ns=time.monotonic_ns(),
            image=bgr,
            width=w,
            height=h,
        )
        self._frame_id += 1
        return pkt

    def _capture_loop(self) -> None:
        while self._running and self._picam is not None:
            pkt = self._capture_once()
            with self._cond:
                self._latest = pkt
                self._cond.notify_all()

    def read(self, timeout_s: float = 1.0) -> FramePacket | None:
        if self._picam is None:
            return None
        if not self.drop_oldest:
            return self._capture_once()
        with self._cond:
            if self._latest is None:
                self._cond.wait(timeout=timeout_s)
            pkt = self._latest
            self._latest = None
            return pkt

    def stop(self) -> None:
        self._running = False
        with self._cond:
            self._cond.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._picam is not None:
            try:
                self._picam.stop()
            finally:
                try:
                    self._picam.close()
                except Exception:
                    pass
                self._picam = None
```

- [ ] **Step 4: Run test to verify it passes and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m2_optimizations.py::test_picamera2_drop_oldest_returns_latest_frame_without_queue_backlog -v`
Expected: PASS.

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/sources/picamera2_src.py tests/test_m2_optimizations.py
git commit -m "perf(m2): add drop-oldest slot=1 background capture to PiCamera2Source"
```

---

### Task 9: `TennisBallDetector` Dynamic ROI Crop + Full-Frame Fallback

**Files:**
- Modify: `src/embed_tracker/detectors/tennis_ball.py`
- Modify: `tests/test_m2_optimizations.py`

**Interfaces:**
- Consumes: `FramePacket`, `roi_hint: tuple[int, int, int, int] | None`
- Produces: `TennisBallDetector(..., use_roi=True)` searching clamped `roi_hint` first and immediately falling back to full frame if ROI yields `None` (also exposes `.last_used_roi: bool` for telemetry/tests).

- [ ] **Step 1: Write the failing tests in `tests/test_m2_optimizations.py`**

Append to `tests/test_m2_optimizations.py`:
```python
import cv2
from embed_tracker.core.types import FramePacket
from embed_tracker.detectors.tennis_ball import TennisBallDetector


def test_detector_uses_roi_when_hit_and_falls_back_when_ball_jumps_outside_roi():
    img = np.full((240, 320, 3), 35, dtype=np.uint8)
    # Ball near bottom-right corner; ROI hint near top-left -> forces fallback
    cv2.circle(img, (280, 200), 16, (30, 235, 215), -1)
    pkt = FramePacket(frame_id=1, timestamp_ns=1, image=img, width=320, height=240)

    det_engine = TennisBallDetector(use_roi=True)
    # Boundary-clamped ROI miss -> full-frame fallback succeeds
    det = det_engine.detect(pkt, roi_hint=(-20, -10, 80, 80))
    assert det is not None
    assert det_engine.last_used_roi is False
    assert abs(det.u - (280 / 320)) < 0.03

    # ROI hit -> avoids full-frame scan
    det2 = det_engine.detect(pkt, roi_hint=(240, 160, 80, 80))
    assert det2 is not None
    assert det_engine.last_used_roi is True
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m2_optimizations.py::test_detector_uses_roi_when_hit_and_falls_back_when_ball_jumps_outside_roi -v`
Expected: FAIL (`AttributeError: 'TennisBallDetector' object has no attribute 'last_used_roi'`).

- [ ] **Step 3: Update `TennisBallDetector.detect` in `src/embed_tracker/detectors/tennis_ball.py`**

Add `self.last_used_roi = False` in `__init__` and update `detect()`:
```python
    def detect(
        self,
        frame: FramePacket,
        roi_hint: tuple[int, int, int, int] | None = None,
    ) -> Detection | None:
        self.last_used_roi = False
        if self.use_roi and roi_hint is not None:
            rx, ry, rw, rh = roi_hint
            x0 = max(0, int(rx))
            y0 = max(0, int(ry))
            x1 = min(frame.width, int(rx + rw))
            y1 = min(frame.height, int(ry + rh))
            if (x1 - x0) >= int(self.min_radius_px * 2) and (y1 - y0) >= int(self.min_radius_px * 2):
                crop = frame.image[y0:y1, x0:x1]
                det = self._detect_in_region(crop, x0, y0, frame.width, frame.height)
                if det is not None:
                    self.last_used_roi = True
                    return det
        return self._detect_in_region(frame.image, 0, 0, frame.width, frame.height)
```

- [ ] **Step 4: Run tests and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest -v`
Expected: PASS.

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/detectors/tennis_ball.py tests/test_m2_optimizations.py
git commit -m "perf(m2): add clamped dynamic ROI search with full-frame fallback to TennisBallDetector"
```

---

## Milestone 3: Jitter Suppression & Predictive Precision Control

### Task 10: `KalmanEstimator` (2D Constant-Velocity Filter + Latency Lead)

**Files:**
- Create: `src/embed_tracker/estimators/kalman.py`
- Modify: `src/embed_tracker/core/registry.py`
- Test: `tests/test_m3_kalman_and_profiled.py`

**Interfaces:**
- Consumes: `StateEstimator`, `Detection`, `TargetState`
- Produces: `KalmanEstimator(process_noise=2.0, measurement_noise=0.002, lead_time_s=0.03, max_coast_s=0.25)` registered as `"kalman"`

- [ ] **Step 1: Write the failing test in `tests/test_m3_kalman_and_profiled.py`**

```python
import statistics
import numpy as np
from embed_tracker.core.types import Detection
from embed_tracker.estimators.kalman import KalmanEstimator


def test_kalman_estimator_reduces_measurement_jitter_and_coasts_brief_miss():
    est = KalmanEstimator(process_noise=1.0, measurement_noise=0.01, lead_time_s=0.04, max_coast_s=0.2)
    rng = np.random.default_rng(7)
    raw_u = []
    filt_u = []
    ts = 1_000_000_000
    for i in range(40):
        noisy = 0.5 + float(rng.normal(0.0, 0.02))
        raw_u.append(noisy)
        det = Detection(u=noisy, v=0.5, radius_px=15.0, confidence=0.9, bbox=(10, 10, 30, 30))
        st = est.update(det, ts + i * 33_000_000)
        filt_u.append(st.u)

    assert statistics.pstdev(filt_u[10:]) < statistics.pstdev(raw_u[10:]) * 0.7

    # Brief 50ms occlusion coasts as visible
    coast = est.update(None, ts + 40 * 33_000_000 + 50_000_000)
    assert coast.visible is True
    # Long 400ms loss drops visibility
    lost = est.update(None, ts + 40 * 33_000_000 + 400_000_000)
    assert lost.visible is False
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m3_kalman_and_profiled.py -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `src/embed_tracker/estimators/kalman.py` and register `"kalman"` in `registry.py`**

Create `src/embed_tracker/estimators/kalman.py`:
```python
"""2D constant-velocity Kalman StateEstimator with latency lead prediction."""

import numpy as np
from embed_tracker.core.interfaces import StateEstimator
from embed_tracker.core.types import Detection, TargetState


class KalmanEstimator(StateEstimator):
    def __init__(
        self,
        process_noise: float = 2.0,
        measurement_noise: float = 0.002,
        lead_time_s: float = 0.03,
        max_coast_s: float = 0.2,
    ):
        self.process_noise = float(process_noise)
        self.measurement_noise = float(measurement_noise)
        self.lead_time_s = float(lead_time_s)
        self.max_coast_s = float(max_coast_s)
        self._x = np.zeros((4, 1), dtype=np.float64)
        self._P = np.eye(4, dtype=np.float64)
        self._initialized = False
        self._last_ts_ns: int | None = None
        self._last_seen_ns: int | None = None

    def reset(self) -> None:
        self._x.fill(0.0)
        self._P = np.eye(4, dtype=np.float64)
        self._initialized = False
        self._last_ts_ns = None
        self._last_seen_ns = None

    def _predict(self, dt: float) -> None:
        F = np.array(
            [
                [1.0, 0.0, dt, 0.0],
                [0.0, 1.0, 0.0, dt],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        q = self.process_noise
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        Q = q * np.array(
            [
                [0.25 * dt4, 0.0, 0.5 * dt3, 0.0],
                [0.0, 0.25 * dt4, 0.0, 0.5 * dt3],
                [0.5 * dt3, 0.0, dt2, 0.0],
                [0.0, 0.5 * dt3, 0.0, dt2],
            ],
            dtype=np.float64,
        )
        self._x = F @ self._x
        self._P = F @ self._P @ F.T + Q

    def update(self, detection: Detection | None, timestamp_ns: int) -> TargetState:
        if not self._initialized:
            if detection is None:
                return TargetState(0.5, 0.5, 0.0, 0.0, False, 0.0, timestamp_ns)
            self._x = np.array([[detection.u], [detection.v], [0.0], [0.0]], dtype=np.float64)
            self._P = np.eye(4, dtype=np.float64) * 0.05
            self._initialized = True
            self._last_ts_ns = timestamp_ns
            self._last_seen_ns = timestamp_ns
            return TargetState(detection.u, detection.v, 0.0, 0.0, True, detection.confidence, timestamp_ns)

        dt = max(1e-4, min(0.5, (timestamp_ns - (self._last_ts_ns or timestamp_ns)) / 1e9))
        self._last_ts_ns = timestamp_ns
        self._predict(dt)

        if detection is not None:
            H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
            R = np.eye(2, dtype=np.float64) * self.measurement_noise
            z = np.array([[detection.u], [detection.v]], dtype=np.float64)
            y = z - H @ self._x
            S = H @ self._P @ H.T + R
            K = self._P @ H.T @ np.linalg.inv(S)
            self._x = self._x + K @ y
            self._P = (np.eye(4) - K @ H) @ self._P
            self._last_seen_ns = timestamp_ns
            visible = True
            conf = detection.confidence
        else:
            since_seen = (timestamp_ns - (self._last_seen_ns or timestamp_ns)) / 1e9
            visible = since_seen <= self.max_coast_s
            conf = 0.0

        lead = self.lead_time_s if visible else 0.0
        u_pred = max(0.0, min(1.0, float(self._x[0, 0] + self._x[2, 0] * lead)))
        v_pred = max(0.0, min(1.0, float(self._x[1, 0] + self._x[3, 0] * lead)))
        return TargetState(
            u=u_pred,
            v=v_pred,
            vu=float(self._x[2, 0]),
            vv=float(self._x[3, 0]),
            visible=visible,
            confidence=conf,
            timestamp_ns=timestamp_ns,
        )
```

In `src/embed_tracker/core/registry.py`, import `KalmanEstimator` and call `reg.register_estimator("kalman", KalmanEstimator)` in `build_default_registry()`.

- [ ] **Step 4: Run tests and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m3_kalman_and_profiled.py -v`
Expected: PASS.

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/estimators/kalman.py src/embed_tracker/core/registry.py tests/test_m3_kalman_and_profiled.py
git commit -m "feat(m3): add 2D constant-velocity KalmanEstimator for jitter reduction and latency lead"
```

---

### Task 11: `ProfiledHomographyController` (Deadband + Hysteresis + Rate Limiting) & `configs/optimized.json`

**Files:**
- Create: `src/embed_tracker/controllers/profiled.py`
- Create: `configs/optimized.json`
- Modify: `src/embed_tracker/core/registry.py`
- Modify: `tests/test_m3_kalman_and_profiled.py`

**Interfaces:**
- Consumes: `TurretController`, `TurretCalibrator`, `clamp_angle`
- Produces: `ProfiledHomographyController(servo_cfg, calibrator=None, lost_timeout_s=0.5, deadband_enter_deg=0.7, deadband_exit_deg=1.3, max_step_deg=3.5)` registered as `"profiled_homography"`

- [ ] **Step 1: Write the failing test in `tests/test_m3_kalman_and_profiled.py`**

Append to `tests/test_m3_kalman_and_profiled.py`:
```python
from embed_tracker.controllers.profiled import ProfiledHomographyController
from embed_tracker.core.config import DEFAULT_CONFIG
from embed_tracker.core.types import TargetState, TurretPose


def test_profiled_controller_applies_deadband_hysteresis_and_step_limit():
    ctrl = ProfiledHomographyController(
        DEFAULT_CONFIG["servo"],
        deadband_enter_deg=0.8,
        deadband_exit_deg=1.5,
        max_step_deg=3.0,
    )
    pose = TurretPose(90.0, 90.0, False)

    # Large error -> step clamped to <= 3.0 deg per axis
    far = TargetState(u=0.95, v=0.05, vu=0.0, vv=0.0, visible=True, confidence=1.0, timestamp_ns=1_000_000_000)
    cmd_far = ctrl.compute(far, pose, dt=0.033)
    assert abs(cmd_far.pan_deg - 90.0) <= 3.0 + 1e-6
    assert abs(cmd_far.tilt_deg - 90.0) <= 3.0 + 1e-6

    # Tiny jitter around center -> locked inside deadband
    near_center = TargetState(u=0.505, v=0.505, vu=0.0, vv=0.0, visible=True, confidence=1.0, timestamp_ns=1_033_000_000)
    cmd_idle = ctrl.compute(near_center, pose, dt=0.033)
    assert cmd_idle.pan_deg == 90.0 and cmd_idle.tilt_deg == 90.0
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m3_kalman_and_profiled.py::test_profiled_controller_applies_deadband_hysteresis_and_step_limit -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `profiled.py`, register it, and add `configs/optimized.json`**

Create `src/embed_tracker/controllers/profiled.py`:
```python
"""Jitter-suppressed Homography controller with hysteresis deadband and step limiting."""

from typing import Any
from embed_tracker.actuators.mock import clamp_angle
from embed_tracker.controllers.homography import TurretCalibrator
from embed_tracker.core.interfaces import TurretController
from embed_tracker.core.types import TargetState, TurretCommand, TurretPose


class ProfiledHomographyController(TurretController):
    def __init__(
        self,
        servo_cfg: dict[str, Any],
        calibrator: TurretCalibrator | None = None,
        lost_timeout_s: float = 0.5,
        deadband_enter_deg: float = 0.7,
        deadband_exit_deg: float = 1.3,
        max_step_deg: float = 3.5,
    ):
        self.servo_cfg = dict(servo_cfg)
        self.calibrator = calibrator or TurretCalibrator()
        self.lost_timeout_s = float(lost_timeout_s)
        self.deadband_enter_deg = float(deadband_enter_deg)
        self.deadband_exit_deg = float(deadband_exit_deg)
        self.max_step_deg = float(max_step_deg)
        self._locked = False
        self._last_seen_ns: int | None = None

    def _step_axis(self, current: float, target: float) -> float:
        diff = target - current
        adiff = abs(diff)
        if self._locked and adiff <= self.deadband_exit_deg:
            return current
        if not self._locked and adiff <= self.deadband_enter_deg:
            return current
        step = min(adiff, self.max_step_deg)
        return current + (step if diff > 0 else -step)

    def compute(
        self,
        state: TargetState,
        current_pose: TurretPose,
        dt: float,
    ) -> TurretCommand:
        if state.visible:
            self._last_seen_ns = state.timestamp_ns
            target_pan, target_tilt = self.calibrator.predict(state.u, state.v, self.servo_cfg)
            err = max(abs(target_pan - current_pose.pan_deg), abs(target_tilt - current_pose.tilt_deg))
            if self._locked and err > self.deadband_exit_deg:
                self._locked = False
            elif not self._locked and err <= self.deadband_enter_deg:
                self._locked = True

            next_pan = clamp_angle(
                self._step_axis(current_pose.pan_deg, target_pan),
                self.servo_cfg["pan_min"],
                self.servo_cfg["pan_max"],
            )
            next_tilt = clamp_angle(
                self._step_axis(current_pose.tilt_deg, target_tilt),
                self.servo_cfg["tilt_min"],
                self.servo_cfg["tilt_max"],
            )
            return TurretCommand(pan_deg=next_pan, tilt_deg=next_tilt, laser_on=True, reason="track_profiled")

        self._locked = False
        if self._last_seen_ns is None or (state.timestamp_ns - self._last_seen_ns) / 1e9 > self.lost_timeout_s:
            return TurretCommand(current_pose.pan_deg, current_pose.tilt_deg, False, "lost_timeout")
        return TurretCommand(current_pose.pan_deg, current_pose.tilt_deg, False, "hold_brief_miss")
```

Register `reg.register_controller("profiled_homography", ProfiledHomographyController)` in `src/embed_tracker/core/registry.py`.

Create `configs/optimized.json`:
```json
{
  "pipeline": {
    "source": {"type": "picamera2", "params": {"size": [640, 480], "fps": 30, "drop_oldest": true}},
    "detector": {"type": "tennis_ball", "params": {"use_roi": true}},
    "estimator": {"type": "kalman", "params": {"lead_time_s": 0.03}},
    "controller": {"type": "profiled_homography", "params": {"deadband_enter_deg": 0.7, "deadband_exit_deg": 1.3, "max_step_deg": 3.5}},
    "actuator": {"type": "pca9685_laser", "params": {}}
  }
}
```

- [ ] **Step 4: Run tests and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest -v`
Expected: PASS.

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/controllers/profiled.py src/embed_tracker/core/registry.py configs/optimized.json tests/test_m3_kalman_and_profiled.py
git commit -m "feat(m3): add ProfiledHomographyController with hysteresis deadband and step limiting"
```

---

## Milestone 4: Calibration, On-Demand MJPEG Preview, and Plugin Extensibility

### Task 12: On-Demand Loopback MJPEG Preview Server (`--preview`)

**Files:**
- Create: `src/embed_tracker/preview/__init__.py`
- Create: `src/embed_tracker/preview/mjpeg.py`
- Modify: `src/embed_tracker/cli/pi_cli.py`
- Modify: `src/embed_tracker/ssh_remote/client.py`
- Test: `tests/test_m4_preview_and_plugins.py`

**Interfaces:**
- Consumes: `FramePacket`, `Detection`, `TurretCommand`
- Produces: `MjpegPreviewServer(host="127.0.0.1", port=8088)` with `.start()`, `.update(frame, det, roi_hint, cmd)`, `.stop()`, and `--preview` flag on `pi_cli.py track`

- [ ] **Step 1: Write the failing test in `tests/test_m4_preview_and_plugins.py`**

```python
import urllib.request
import numpy as np
from embed_tracker.core.types import Detection, FramePacket, TurretCommand
from embed_tracker.preview.mjpeg import MjpegPreviewServer


def test_mjpeg_preview_server_renders_annotated_snapshot_on_loopback():
    srv = MjpegPreviewServer(host="127.0.0.1", port=0)
    srv.start()
    try:
        img = np.zeros((120, 160, 3), dtype=np.uint8)
        pkt = FramePacket(1, 100, img, 160, 120)
        det = Detection(0.5, 0.5, 12.0, 0.9, (68, 48, 24, 24))
        cmd = TurretCommand(90.0, 90.0, True, "test")
        srv.update(pkt, det, (50, 30, 60, 60), cmd)

        url = f"http://127.0.0.1:{srv.port}/snapshot.jpg"
        data = urllib.request.urlopen(url, timeout=2.0).read()
        assert data[:2] == b"\xff\xd8"  # valid JPEG SOI
    finally:
        srv.stop()
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m4_preview_and_plugins.py -v`
Expected: FAIL with `ModuleNotFoundError`.

- [ ] **Step 3: Implement `preview/mjpeg.py` and wire `--preview` into `pi_cli.py` and `ssh_remote/client.py`**

Create `src/embed_tracker/preview/__init__.py` and `src/embed_tracker/preview/mjpeg.py`:
```python
"""On-demand loopback MJPEG/JPEG preview server for calibration and debugging."""

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
import cv2
from embed_tracker.core.types import Detection, FramePacket, TurretCommand


def annotate_frame(
    pkt: FramePacket,
    det: Detection | None,
    roi_hint: tuple[int, int, int, int] | None,
    cmd: TurretCommand | None,
) -> bytes:
    canvas = pkt.image.copy()
    if roi_hint is not None:
        rx, ry, rw, rh = roi_hint
        cv2.rectangle(canvas, (rx, ry), (rx + rw, ry + rh), (255, 200, 0), 1)
    if det is not None:
        cx, cy = int(det.u * pkt.width), int(det.v * pkt.height)
        cv2.circle(canvas, (cx, cy), max(4, int(det.radius_px)), (0, 255, 0), 2)
    if cmd is not None:
        cv2.putText(
            canvas,
            f"pan={cmd.pan_deg:.1f} tilt={cmd.tilt_deg:.1f} laser={'ON' if cmd.laser_on else 'OFF'}",
            (8, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
        )
    ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
    if not ok:
        return b""
    return buf.tobytes()


class MjpegPreviewServer:
    def __init__(self, host: str = "127.0.0.1", port: int = 8088):
        self.host = host
        self._requested_port = int(port)
        self.port = int(port)
        self._lock = threading.Lock()
        self._latest_jpeg: bytes = b""
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def update(
        self,
        pkt: FramePacket,
        det: Detection | None,
        roi_hint: tuple[int, int, int, int] | None,
        cmd: TurretCommand | None,
    ) -> None:
        jpg = annotate_frame(pkt, det, roi_hint, cmd)
        if jpg:
            with self._lock:
                self._latest_jpeg = jpg

    def start(self) -> None:
        parent = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt: str, *args: Any) -> None:
                pass

            def do_GET(self) -> None:
                if self.path == "/snapshot.jpg":
                    with parent._lock:
                        jpg = parent._latest_jpeg
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                elif self.path == "/stream.mjpg":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    while parent._server is not None:
                        with parent._lock:
                            jpg = parent._latest_jpeg
                        if jpg:
                            try:
                                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                            except Exception:
                                break
                        time.sleep(0.05)
                else:
                    body = b'<html><body><img src="/stream.mjpg"/></body></html>'
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(body)

        self._server = ThreadingHTTPServer((self.host, self._requested_port), _Handler)
        self.port = int(self._server.server_address[1])
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        srv = self._server
        self._server = None
        if srv is not None:
            srv.shutdown()
            srv.server_close()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
```

Update `src/embed_tracker/cli/pi_cli.py` in `_handle_track` and parser:
```python
    track_p.add_argument("--preview", action="store_true")
    track_p.add_argument("--preview-port", type=int, default=8088)
```
```python
def _handle_track(args: argparse.Namespace, cfg: dict[str, Any]) -> int:
    from embed_tracker.preview.mjpeg import MjpegPreviewServer

    reg = build_default_registry()
    source, detector, estimator, controller, actuator = reg.build_pipeline(cfg)
    preview = MjpegPreviewServer(host="127.0.0.1", port=args.preview_port) if args.preview else None
    if preview is not None:
        preview.start()
    runner = PipelineRunner(
        source=source,
        detector=detector,
        estimator=estimator,
        controller=controller,
        actuator=actuator,
        control_hz=float(cfg["tracking"]["control_hz"]),
        metrics_path=args.metrics_out,
        armed=bool(args.armed),
        preview_callback=preview.update if preview is not None else None,
    )

    def _sig_handler(signum: int, frame: Any) -> None:
        runner.request_stop()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    try:
        records = runner.run(max_frames=args.max_frames, duration_s=args.duration)
    finally:
        if preview is not None:
            preview.stop()
    print(json.dumps({"frames": len(records), "metrics_out": args.metrics_out}))
    return 0
```

Add `preview_tunnel_cmd` to `RemotePiClient` in `src/embed_tracker/ssh_remote/client.py`:
```python
    def preview_tunnel_cmd(self, port: int = 8088) -> list[str]:
        p = int(port)
        return ["ssh", "-N", "-L", f"{p}:127.0.0.1:{p}", self.host]
```

- [ ] **Step 4: Run test and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m4_preview_and_plugins.py -v`
Expected: PASS.

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/preview/__init__.py src/embed_tracker/preview/mjpeg.py src/embed_tracker/cli/pi_cli.py src/embed_tracker/ssh_remote/client.py tests/test_m4_preview_and_plugins.py
git commit -m "feat(m4): add on-demand loopback MJPEG preview server for SSH tunneling"
```

---

### Task 13: Plugin Extensibility (`ColorBlobDetector`, `EmaEstimator`) & Interactive Calibration CLI

**Files:**
- Create: `src/embed_tracker/detectors/color_blob.py`
- Create: `src/embed_tracker/estimators/ema.py`
- Create: `configs/color_blob_demo.json`
- Modify: `src/embed_tracker/core/registry.py`
- Modify: `src/embed_tracker/cli/pi_cli.py`
- Modify: `tests/test_m4_preview_and_plugins.py`

**Interfaces:**
- Consumes: `TargetDetector`, `StateEstimator`, `TurretCalibrator`, `save_config`
- Produces:
  - `ColorBlobDetector(h_min, h_max, s_min, s_max, v_min, v_max, min_area_px=120.0)` registered as `"color_blob"`
  - `EmaEstimator(alpha=0.45)` registered as `"ema"`
  - `pi_cli.py calibrate --points <json>` or interactive point capture saving updated `calibration.points` to config

- [ ] **Step 1: Write the failing test in `tests/test_m4_preview_and_plugins.py`**

Append to `tests/test_m4_preview_and_plugins.py`:
```python
import cv2
from embed_tracker.core.config import load_config
from embed_tracker.core.registry import build_default_registry
from embed_tracker.core.runner import PipelineRunner
from embed_tracker.core.types import FramePacket


def test_swapping_detector_and_estimator_via_config_tracks_blue_target():
    cfg = load_config("configs/color_blob_demo.json")
    cfg["pipeline"]["source"] = {"type": "synthetic", "params": {"width": 160, "height": 120, "max_frames": 2}}
    cfg["pipeline"]["actuator"] = {"type": "mock", "params": {}}
    reg = build_default_registry()
    source, detector, estimator, controller, actuator = reg.build_pipeline(cfg)

    # Inject a blue square directly via detector check
    img = np.zeros((120, 160, 3), dtype=np.uint8)
    cv2.rectangle(img, (100, 40), (130, 70), (240, 30, 20), -1)  # BGR blue -> HSV H~115
    det = detector.detect(FramePacket(0, 1, img, 160, 120))
    assert det is not None
    assert abs(det.u - (115 / 160)) < 0.05

    runner = PipelineRunner(source, detector, estimator, controller, actuator, control_hz=120.0)
    assert len(runner.run()) == 2
```

- [ ] **Step 2: Run test to verify it fails**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest tests/test_m4_preview_and_plugins.py::test_swapping_detector_and_estimator_via_config_tracks_blue_target -v`
Expected: FAIL.

- [ ] **Step 3: Implement `color_blob.py`, `ema.py`, `configs/color_blob_demo.json`, register plugins, and add `calibrate` command**

Create `src/embed_tracker/detectors/color_blob.py`:
```python
"""Generic HSV ColorBlobDetector demonstrating framework TargetDetector swappability."""

import cv2
import numpy as np
from embed_tracker.core.interfaces import TargetDetector
from embed_tracker.core.types import Detection, FramePacket


class ColorBlobDetector(TargetDetector):
    def __init__(
        self,
        h_min: int = 100,
        h_max: int = 130,
        s_min: int = 80,
        s_max: int = 255,
        v_min: int = 60,
        v_max: int = 255,
        min_area_px: float = 120.0,
    ):
        self.lower = np.array([h_min, s_min, v_min], dtype=np.uint8)
        self.upper = np.array([h_max, s_max, v_max], dtype=np.uint8)
        self.min_area_px = float(min_area_px)

    def detect(
        self,
        frame: FramePacket,
        roi_hint: tuple[int, int, int, int] | None = None,
    ) -> Detection | None:
        hsv = cv2.cvtColor(frame.image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area < self.min_area_px:
            return None
        x, y, w, h = cv2.boundingRect(largest)
        return Detection(
            u=(x + 0.5 * w) / max(1, frame.width),
            v=(y + 0.5 * h) / max(1, frame.height),
            radius_px=0.5 * max(w, h),
            confidence=1.0,
            bbox=(x, y, w, h),
        )
```

Create `src/embed_tracker/estimators/ema.py`:
```python
"""Exponential Moving Average StateEstimator for benchmark comparison."""

from embed_tracker.core.interfaces import StateEstimator
from embed_tracker.core.types import Detection, TargetState


class EmaEstimator(StateEstimator):
    def __init__(self, alpha: float = 0.45):
        self.alpha = max(0.01, min(1.0, float(alpha)))
        self._u: float | None = None
        self._v: float | None = None

    def reset(self) -> None:
        self._u = None
        self._v = None

    def update(self, detection: Detection | None, timestamp_ns: int) -> TargetState:
        if detection is None:
            return TargetState(self._u or 0.5, self._v or 0.5, 0.0, 0.0, False, 0.0, timestamp_ns)
        if self._u is None or self._v is None:
            self._u, self._v = detection.u, detection.v
        else:
            self._u = self.alpha * detection.u + (1.0 - self.alpha) * self._u
            self._v = self.alpha * detection.v + (1.0 - self.alpha) * self._v
        return TargetState(self._u, self._v, 0.0, 0.0, True, detection.confidence, timestamp_ns)
```

Create `configs/color_blob_demo.json`:
```json
{
  "pipeline": {
    "source": {"type": "picamera2", "params": {"size": [640, 480], "fps": 30, "drop_oldest": true}},
    "detector": {"type": "color_blob", "params": {"h_min": 100, "h_max": 130, "s_min": 80, "v_min": 60}},
    "estimator": {"type": "ema", "params": {"alpha": 0.45}},
    "controller": {"type": "profiled_homography", "params": {}},
    "actuator": {"type": "pca9685_laser", "params": {}}
  }
}
```

Register `"color_blob"` and `"ema"` in `src/embed_tracker/core/registry.py`:
```python
from embed_tracker.detectors.color_blob import ColorBlobDetector
from embed_tracker.estimators.ema import EmaEstimator
```
```python
    reg.register_detector("color_blob", ColorBlobDetector)
    reg.register_estimator("ema", EmaEstimator)
```

Add `calibrate` subcommand in `src/embed_tracker/cli/pi_cli.py`:
```python
    cal_p = sub.add_parser("calibrate")
    cal_p.add_argument("--points-json", required=True, help="JSON list of {u, v, pan, tilt}")
    cal_p.add_argument("--out-config", default="configs/optimized.json")
```
```python
def _handle_calibrate(args: argparse.Namespace, cfg: dict[str, Any]) -> int:
    from embed_tracker.controllers.homography import TurretCalibrator
    from embed_tracker.core.config import save_config

    pts = json.loads(Path(args.points_json).read_text(encoding="utf-8"))
    cal = TurretCalibrator(pts)
    if not cal.is_calibrated:
        raise ValueError("Calibration requires >= 4 non-collinear points")
    cfg["calibration"]["points"] = cal.points
    save_config(cfg, args.out_config)
    print(json.dumps({"calibrated": True, "points": len(cal.points), "out_config": args.out_config}))
    return 0
```

- [ ] **Step 4: Run full test suite and commit**

Run: `/home/yh/projects/embed-tracker/.venv/bin/pytest -v`
Expected: PASS.

```bash
cd /home/yh/projects/embed-tracker
git add src/embed_tracker/detectors/color_blob.py src/embed_tracker/estimators/ema.py src/embed_tracker/core/registry.py src/embed_tracker/cli/pi_cli.py configs/color_blob_demo.json tests/test_m4_preview_and_plugins.py
git commit -m "feat(m4): add ColorBlobDetector, EmaEstimator plugins, and calibration persistence"
```

---

### Task 14: End-to-End Local Synthetic Benchmark Verification & `README.md`

**Files:**
- Create: `README.md`
- Create: `scripts/run_local_benchmark.py`

**Interfaces:**
- Consumes: `PipelineRunner`, `build_default_registry`, `load_config`, `compare_runs`
- Produces: Reproducible local M1 (`configs/baseline.json`) vs M3 (`configs/optimized.json`) synthetic benchmark & `README.md` documenting SSH setup, servo commands, calibration, preview tunnel, and milestone comparison.

- [ ] **Step 1: Write `scripts/run_local_benchmark.py` and `README.md`**

Create `scripts/run_local_benchmark.py`:
```python
"""Reproducible local M1 (baseline) vs M3 (optimized) synthetic benchmark."""

from pathlib import Path
from embed_tracker.bench.report import compare_runs
from embed_tracker.core.config import load_config
from embed_tracker.core.registry import build_default_registry
from embed_tracker.core.runner import PipelineRunner


def run_profile(cfg_path: str, out_path: str) -> None:
    cfg = load_config(cfg_path)
    cfg["pipeline"]["source"] = {
        "type": "synthetic",
        "params": {"width": 640, "height": 480, "max_frames": 90, "trajectory": "circle", "noise_std": 3.0},
    }
    cfg["pipeline"]["actuator"] = {"type": "mock", "params": {}}
    reg = build_default_registry()
    source, detector, estimator, controller, actuator = reg.build_pipeline(cfg)
    runner = PipelineRunner(
        source=source,
        detector=detector,
        estimator=estimator,
        controller=controller,
        actuator=actuator,
        control_hz=120.0,
        metrics_path=out_path,
        armed=True,
    )
    runner.run()


if __name__ == "__main__":
    Path("results").mkdir(exist_ok=True)
    run_profile("configs/baseline.json", "results/bench_m1.jsonl")
    run_profile("configs/optimized.json", "results/bench_m3.jsonl")
    print(compare_runs("results/bench_m1.jsonl", "results/bench_m3.jsonl"))
```

Create `README.md` covering:
- 5-layer framework architecture (`FrameSource` -> `TargetDetector` -> `StateEstimator` -> `TurretController` -> `TurretActuator`)
- Local setup (`uv venv .venv && uv pip install --python .venv/bin/python pytest numpy opencv-python-headless`)
- `embed-tracker deploy`, `embed-tracker servo set|center|sweep|release`, `embed-tracker track --config configs/optimized.json`, `ssh -N -L 8088:127.0.0.1:8088 lan-pi`, and `embed-tracker bench results/bench_m1.jsonl --compare results/bench_m3.jsonl`.

- [ ] **Step 2: Run full `pytest` and `scripts/run_local_benchmark.py`, then verify `deploy` + `servo status/center/release` on `lan-pi` (only if user wants live hardware test at execution time)**

Run:
```bash
/home/yh/projects/embed-tracker/.venv/bin/pytest -v
PYTHONPATH=src /home/yh/projects/embed-tracker/.venv/bin/python scripts/run_local_benchmark.py
```

- [ ] **Step 3: Commit**

```bash
cd /home/yh/projects/embed-tracker
git add README.md scripts/run_local_benchmark.py
git commit -m "docs: add usage guide and reproducible M1-vs-M3 benchmark runner"
```
