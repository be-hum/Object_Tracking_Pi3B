"""Direct unsmoothed Homography TurretController (M1 baseline)."""

from typing import Any
from embed_tracker.controllers.homography import TurretCalibrator
from embed_tracker.core.interfaces import TurretController
from embed_tracker.core.types import TargetState, TurretCommand, TurretPose


class DirectHomographyController(TurretController):
    def __init__(
        self,
        servo_cfg: dict[str, Any],
        calibrator: TurretCalibrator | None = None,
        lost_timeout_s: float = 0.5,
    ):
        self.servo_cfg = dict(servo_cfg)
        self.calibrator = calibrator or TurretCalibrator()
        self.lost_timeout_s = float(lost_timeout_s)
        self._last_seen_ns: int | None = None

    def compute(
        self,
        state: TargetState,
        current_pose: TurretPose,
        dt: float,
    ) -> TurretCommand:
        if state.visible:
            self._last_seen_ns = state.timestamp_ns
            pan, tilt = self.calibrator.predict(state.u, state.v, self.servo_cfg)
            return TurretCommand(pan_deg=pan, tilt_deg=tilt, laser_on=True, reason="track_direct")

        if self._last_seen_ns is None or (state.timestamp_ns - self._last_seen_ns) / 1e9 > self.lost_timeout_s:
            return TurretCommand(
                pan_deg=current_pose.pan_deg,
                tilt_deg=current_pose.tilt_deg,
                laser_on=False,
                reason="lost_timeout",
            )
        return TurretCommand(
            pan_deg=current_pose.pan_deg,
            tilt_deg=current_pose.tilt_deg,
            laser_on=False,
            reason="hold_brief_miss",
        )
