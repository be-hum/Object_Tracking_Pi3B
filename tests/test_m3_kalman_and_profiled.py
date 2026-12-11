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

