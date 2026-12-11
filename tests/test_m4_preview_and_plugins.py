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
        assert data[:2] == b"\xff\xd8"
    finally:
        srv.stop()


import json
import cv2
from embed_tracker.cli.pi_cli import main as pi_main
from embed_tracker.core.config import load_config
from embed_tracker.core.registry import build_default_registry
from embed_tracker.core.runner import PipelineRunner


def test_swapping_detector_and_estimator_via_config_tracks_blue_target():
    cfg = load_config("configs/color_blob_demo.json")
    cfg["pipeline"]["source"] = {"type": "synthetic", "params": {"width": 160, "height": 120, "max_frames": 2}}
    cfg["pipeline"]["actuator"] = {"type": "mock", "params": {}}
    reg = build_default_registry()
    source, detector, estimator, controller, actuator = reg.build_pipeline(cfg)

    img = np.zeros((120, 160, 3), dtype=np.uint8)
    cv2.rectangle(img, (100, 40), (130, 70), (240, 30, 20), -1)  # BGR blue -> HSV H~115
    det = detector.detect(FramePacket(0, 1, img, 160, 120))
    assert det is not None
    assert abs(det.u - (115 / 160)) < 0.05

    runner = PipelineRunner(source, detector, estimator, controller, actuator, control_hz=120.0)
    assert len(runner.run()) == 2


def test_pi_cli_calibrate_persists_valid_homography_points(tmp_path):
    pts_file = tmp_path / "pts.json"
    out_cfg = tmp_path / "calibrated.json"
    pts_file.write_text(json.dumps([
        {"u": 0.2, "v": 0.2, "pan": 75.0, "tilt": 105.0},
        {"u": 0.8, "v": 0.2, "pan": 105.0, "tilt": 105.0},
        {"u": 0.8, "v": 0.8, "pan": 105.0, "tilt": 75.0},
        {"u": 0.2, "v": 0.8, "pan": 75.0, "tilt": 75.0},
    ]))
    rc = pi_main(["calibrate", "--points-json", str(pts_file), "--out-config", str(out_cfg)])
    assert rc == 0
    saved = load_config(out_cfg)
    assert len(saved["calibration"]["points"]) == 4

