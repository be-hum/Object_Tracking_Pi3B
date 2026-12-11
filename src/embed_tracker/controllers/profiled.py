"""Jitter-suppressed Homography controller with hysteresis deadband and step limiting."""

from typing import Any
from embed_tracker.actuators.mock import clamp_angle
from embed_tracker.controllers.homography import TurretCalibrator
from embed_tracker.core.interfaces import TurretController
from embed_tracker.core.types import TargetState, TurretCommand, TurretPose


class ProfiledHomographyController(TurretController):
    def __init__(
        self,
        servo_cfg: dict[str, Any],
        calibrator: TurretCalibrator | None = None,
        lost_timeout_s: float = 0.5,
        deadband_enter_deg: float = 0.7,
        deadband_exit_deg: float = 1.3,
        max_step_deg: float = 3.5,
    ):
        self.servo_cfg = dict(servo_cfg)
        self.calibrator = calibrator or TurretCalibrator()
        self.lost_timeout_s = float(lost_timeout_s)
        self.deadband_enter_deg = float(deadband_enter_deg)
        self.deadband_exit_deg = float(deadband_exit_deg)
        self.max_step_deg = float(max_step_deg)
        self._locked = False
        self._last_seen_ns: int | None = None

    def _step_axis(self, current: float, target: float) -> float:
        diff = target - current
        adiff = abs(diff)
        if self._locked and adiff <= self.deadband_exit_deg:
            return current
        if not self._locked and adiff <= self.deadband_enter_deg:
            return current
        step = min(adiff, self.max_step_deg)
        return current + (step if diff > 0 else -step)

    def compute(
        self,
        state: TargetState,
        current_pose: TurretPose,
        dt: float,
    ) -> TurretCommand:
        if state.visible:
            self._last_seen_ns = state.timestamp_ns
            target_pan, target_tilt = self.calibrator.predict(state.u, state.v, self.servo_cfg)
            err = max(abs(target_pan - current_pose.pan_deg), abs(target_tilt - current_pose.tilt_deg))
            if self._locked and err > self.deadband_exit_deg:
                self._locked = False
            elif not self._locked and err <= self.deadband_enter_deg:
                self._locked = True

            next_pan = clamp_angle(
                self._step_axis(current_pose.pan_deg, target_pan),
                self.servo_cfg["pan_min"],
                self.servo_cfg["pan_max"],
            )
            next_tilt = clamp_angle(
                self._step_axis(current_pose.tilt_deg, target_tilt),
                self.servo_cfg["tilt_min"],
                self.servo_cfg["tilt_max"],
            )
            return TurretCommand(pan_deg=next_pan, tilt_deg=next_tilt, laser_on=True, reason="track_profiled")

        self._locked = False
        if self._last_seen_ns is None or (state.timestamp_ns - self._last_seen_ns) / 1e9 > self.lost_timeout_s:
            return TurretCommand(current_pose.pan_deg, current_pose.tilt_deg, False, "lost_timeout")
        return TurretCommand(current_pose.pan_deg, current_pose.tilt_deg, False, "hold_brief_miss")
