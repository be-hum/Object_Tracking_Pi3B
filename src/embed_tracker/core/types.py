"""Standard data structures shared across all embed_tracker pipeline stages."""

from dataclasses import asdict, dataclass
from typing import Any
import numpy as np


@dataclass(slots=True)
class FramePacket:
    frame_id: int
    timestamp_ns: int
    image: np.ndarray  # BGR uint8, shape (H, W, 3)
    width: int
    height: int


@dataclass(slots=True)
class Detection:
    u: float
    v: float
    radius_px: float
    confidence: float
    bbox: tuple[int, int, int, int]  # (x, y, w, h)


@dataclass(slots=True)
class TargetState:
    u: float
    v: float
    vu: float
    vv: float
    visible: bool
    confidence: float
    timestamp_ns: int


@dataclass(slots=True)
class TurretPose:
    pan_deg: float
    tilt_deg: float
    laser_on: bool


@dataclass(slots=True)
class TurretCommand:
    pan_deg: float
    tilt_deg: float
    laser_on: bool
    reason: str


@dataclass(slots=True)
class CycleMetrics:
    frame_id: int
    capture_ms: float
    detect_ms: float
    control_ms: float
    e2e_ms: float
    rss_mb: float
    target_u: float | None
    target_v: float | None
    pan_deg: float
    tilt_deg: float
    servo_delta_deg: float
    laser_on: bool

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)
