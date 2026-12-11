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
