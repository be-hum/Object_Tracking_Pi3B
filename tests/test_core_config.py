import json
import math
import numpy as np
import pytest

from embed_tracker.core.config import DEFAULT_CONFIG, load_config, validate_servo_bounds
from embed_tracker.core.types import FramePacket, TurretCommand


def test_load_config_merges_defaults_and_validates_bounds(tmp_path):
    cfg_file = tmp_path / "cfg.json"
    cfg_file.write_text(json.dumps({"servo": {"pan_min": 65.0, "pan_max": 115.0}}))

    cfg = load_config(cfg_file)
    assert cfg["servo"]["pan_min"] == 65.0
    assert cfg["servo"]["pan_max"] == 115.0
    assert cfg["servo"]["tilt_channel"] == 2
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
    img = np.zeros((10, 20, 3), dtype=np.uint8)
    pkt = FramePacket(frame_id=1, timestamp_ns=1000, image=img, width=20, height=10)
    cmd = TurretCommand(pan_deg=90.0, tilt_deg=90.0, laser_on=False, reason="init")
    assert pkt.width == 20 and cmd.reason == "init"
