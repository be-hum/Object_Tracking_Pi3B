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
