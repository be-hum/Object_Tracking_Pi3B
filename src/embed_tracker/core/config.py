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
        "tilt_channel": 2,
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


def _require_finite_number(val: Any, name: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"Expected numeric value for {name}: {val!r}")
    f = float(val)
    if not math.isfinite(f):
        raise ValueError(f"Non-finite value for {name}: {val}")
    return f


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    merged = copy.deepcopy(base)
    for key, val in override.items():
        if isinstance(val, dict) and isinstance(merged.get(key), dict):
            # When swapping a plugin's "type", don't bleed the previous plugin's "params".
            if "type" in val and val["type"] != merged[key].get("type"):
                merged[key] = copy.deepcopy(val)
                merged[key].setdefault("params", {})
            else:
                merged[key] = _deep_merge(merged[key], val)
        else:
            merged[key] = copy.deepcopy(val)
    return merged


def validate_servo_bounds(servo_cfg: dict[str, Any]) -> None:
    pan_min = _require_finite_number(servo_cfg["pan_min"], "pan_min")
    pan_max = _require_finite_number(servo_cfg["pan_max"], "pan_max")
    tilt_min = _require_finite_number(servo_cfg["tilt_min"], "tilt_min")
    tilt_max = _require_finite_number(servo_cfg["tilt_max"], "tilt_max")
    pan_center = _require_finite_number(servo_cfg["pan_center"], "pan_center")
    tilt_center = _require_finite_number(servo_cfg["tilt_center"], "tilt_center")

    if not (0.0 <= pan_min < pan_max <= 180.0):
        raise ValueError("pan_min/pan_max must satisfy 0 <= pan_min < pan_max <= 180")
    if not (0.0 <= tilt_min < tilt_max <= 180.0):
        raise ValueError("tilt_min/tilt_max must satisfy 0 <= tilt_min < tilt_max <= 180")
    if not (pan_min <= pan_center <= pan_max):
        raise ValueError("pan_center must lie within [pan_min, pan_max]")
    if not (tilt_min <= tilt_center <= tilt_max):
        raise ValueError("tilt_center must lie within [tilt_min, tilt_max]")

    pan_ch = int(servo_cfg["pan_channel"])
    tilt_ch = int(servo_cfg["tilt_channel"])
    if isinstance(servo_cfg["pan_channel"], bool) or isinstance(servo_cfg["tilt_channel"], bool):
        raise ValueError("Servo channel must be an integer 0..15")
    if not (0 <= pan_ch <= 15) or not (0 <= tilt_ch <= 15):
        raise ValueError("Servo channels must be in range 0..15")
    if pan_ch == tilt_ch:
        raise ValueError("pan_channel and tilt_channel must differ")

    freq_hz = _require_finite_number(servo_cfg["freq_hz"], "freq_hz")
    min_us = _require_finite_number(servo_cfg["min_us"], "min_us")
    max_us = _require_finite_number(servo_cfg["max_us"], "max_us")
    if freq_hz <= 0 or freq_hz > 400:
        raise ValueError("freq_hz must be in (0, 400]")
    if not (0 < min_us < max_us):
        raise ValueError("Pulse range must satisfy 0 < min_us < max_us")


def validate_tracking_cfg(tracking_cfg: dict[str, Any]) -> None:
    control_hz = _require_finite_number(tracking_cfg["control_hz"], "control_hz")
    lost_timeout_s = _require_finite_number(tracking_cfg["lost_timeout_s"], "lost_timeout_s")
    if control_hz <= 0:
        raise ValueError("control_hz must be > 0")
    if lost_timeout_s < 0:
        raise ValueError("lost_timeout_s must be >= 0")


def load_config(path: str | Path | None = None) -> dict[str, Any]:
    if path is None:
        cfg = copy.deepcopy(DEFAULT_CONFIG)
    else:
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(raw, dict):
            raise ValueError("Config root must be a JSON object")
        cfg = _deep_merge(DEFAULT_CONFIG, raw)
    validate_servo_bounds(cfg["servo"])
    validate_tracking_cfg(cfg["tracking"])
    return cfg


def save_config(cfg: dict[str, Any], path: str | Path) -> None:
    validate_servo_bounds(cfg["servo"])
    validate_tracking_cfg(cfg["tracking"])
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
