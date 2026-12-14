import numpy as np

from embed_tracker.controllers.direct import DirectHomographyController
from embed_tracker.controllers.homography import TurretCalibrator
from embed_tracker.core.config import DEFAULT_CONFIG
from embed_tracker.core.types import FramePacket, TurretPose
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

    empty = FramePacket(0, 1_100_000_000, np.zeros((10, 10, 3), dtype=np.uint8), 10, 10)
    state_hit = est.update(TennisBallDetector().detect(empty), timestamp_ns=1_100_000_000)
    assert state_hit.visible is False


def test_tennis_ball_detector_ignores_large_irregular_or_elongated_same_color_distractors():
    import cv2

    img = np.full((240, 320, 3), 30, dtype=np.uint8)
    # Large oval same-color distractor (high area, elongated aspect > 2:1, ~0.65 circularity)
    cv2.ellipse(img, (85, 120), (65, 28), 0, 0, 360, (30, 235, 215), -1)
    # Smaller genuinely round tennis ball on the right
    cv2.circle(img, (240, 130), 16, (30, 235, 215), -1)

    pkt = FramePacket(0, 1, img, 320, 240)
    det = TennisBallDetector(min_circularity=0.45).detect(pkt)
    assert det is not None
    assert abs(det.u - (240 / 320)) < 0.04
    assert abs(det.v - (130 / 240)) < 0.04
