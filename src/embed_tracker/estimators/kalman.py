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

        prev_ts = self._last_ts_ns if self._last_ts_ns is not None else timestamp_ns
        dt = max(1e-4, min(0.5, (timestamp_ns - prev_ts) / 1e9))
        self._last_ts_ns = timestamp_ns

        if detection is not None:
            self._predict(dt)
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
            last_seen = self._last_seen_ns if self._last_seen_ns is not None else timestamp_ns
            since_seen = (timestamp_ns - last_seen) / 1e9
            if since_seen <= self.max_coast_s:
                self._predict(dt)
                visible = True
            else:
                # Target lost beyond coast window: freeze state instead of drifting covariance unboundedly.
                self._x[2, 0] = 0.0
                self._x[3, 0] = 0.0
                visible = False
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
