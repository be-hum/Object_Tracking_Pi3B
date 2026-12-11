"""Abstract interfaces defining the 5-stage tracking framework."""

from abc import ABC, abstractmethod
from embed_tracker.core.types import (
    Detection,
    FramePacket,
    TargetState,
    TurretCommand,
    TurretPose,
)


class FrameSource(ABC):
    @abstractmethod
    def start(self) -> None:
        """Open camera or video stream."""

    @abstractmethod
    def read(self, timeout_s: float = 1.0) -> FramePacket | None:
        """Return next BGR FramePacket or None on timeout/EOF."""

    @abstractmethod
    def stop(self) -> None:
        """Release underlying capture resources."""


class TargetDetector(ABC):
    @abstractmethod
    def detect(
        self,
        frame: FramePacket,
        roi_hint: tuple[int, int, int, int] | None = None,
    ) -> Detection | None:
        """Detect target inside frame, optionally prioritizing roi_hint (x, y, w, h)."""


class StateEstimator(ABC):
    @abstractmethod
    def reset(self) -> None:
        """Reset filter internal state."""

    @abstractmethod
    def update(self, detection: Detection | None, timestamp_ns: int) -> TargetState:
        """Update state estimate from current detection (or None if missed)."""


class TurretController(ABC):
    @abstractmethod
    def compute(
        self,
        state: TargetState,
        current_pose: TurretPose,
        dt: float,
    ) -> TurretCommand:
        """Compute next clamped servo + laser command."""


class TurretActuator(ABC):
    @abstractmethod
    def initialize(self) -> None:
        """Initialize servo driver and laser GPIO in safe disarmed state."""

    @abstractmethod
    def apply(self, cmd: TurretCommand) -> TurretPose:
        """Apply pan/tilt/laser command and return resulting pose."""

    @abstractmethod
    def set_armed(self, armed: bool) -> None:
        """Enable or disable laser output interlock."""

    @abstractmethod
    def release(self) -> None:
        """Disable servo PWM and turn off laser."""

    @abstractmethod
    def emergency_stop(self) -> None:
        """Force laser off immediately and release servos."""
