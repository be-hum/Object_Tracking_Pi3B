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
