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
            return TargetState(
                self._u if self._u is not None else 0.5,
                self._v if self._v is not None else 0.5,
                0.0,
                0.0,
                False,
                0.0,
                timestamp_ns,
            )
        if self._u is None or self._v is None:
            self._u, self._v = detection.u, detection.v
        else:
            self._u = self.alpha * detection.u + (1.0 - self.alpha) * self._u
            self._v = self.alpha * detection.v + (1.0 - self.alpha) * self._v
        return TargetState(self._u, self._v, 0.0, 0.0, True, detection.confidence, timestamp_ns)
