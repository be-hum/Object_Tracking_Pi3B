"""Jitter-suppressed Homography controller with hysteresis deadband and step/accel limiting."""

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
        max_accel_deg_s2: float | None = None,
    ):
        self.servo_cfg = dict(servo_cfg)
        self.calibrator = calibrator or TurretCalibrator()
        self.lost_timeout_s = float(lost_timeout_s)
        self.deadband_enter_deg = float(deadband_enter_deg)
        self.deadband_exit_deg = float(deadband_exit_deg)
        self.max_step_deg = float(max_step_deg)
        self.max_accel_deg_s2 = float(max_accel_deg_s2) if max_accel_deg_s2 is not None else None
        self._locked = False
        self._last_seen_ns: int | None = None
        self._vel_pan = 0.0
        self._vel_tilt = 0.0

    def _step_axis(self, current: float, target: float, prev_vel: float, dt: float) -> tuple[float, float]:
        diff = target - current
        adiff = abs(diff)
        if self._locked and adiff <= self.deadband_exit_deg:
            return current, 0.0
        if not self._locked and adiff <= self.deadband_enter_deg:
            return current, 0.0

        step = min(adiff, self.max_step_deg)
        signed_step = step if diff > 0 else -step
        if self.max_accel_deg_s2 is not None and dt > 0:
            desired_vel = signed_step / dt
            max_dv = self.max_accel_deg_s2 * dt
            dv = max(-max_dv, min(max_dv, desired_vel - prev_vel))
            vel = prev_vel + dv
            accel_step = vel * dt
            if abs(accel_step) > adiff:
                accel_step = diff
            if abs(accel_step) > self.max_step_deg:
                accel_step = self.max_step_deg if accel_step > 0 else -self.max_step_deg
            return current + accel_step, accel_step / dt
        return current + signed_step, (signed_step / dt if dt > 0 else 0.0)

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

            raw_pan, self._vel_pan = self._step_axis(current_pose.pan_deg, target_pan, self._vel_pan, dt)
            raw_tilt, self._vel_tilt = self._step_axis(current_pose.tilt_deg, target_tilt, self._vel_tilt, dt)
            next_pan = clamp_angle(raw_pan, self.servo_cfg["pan_min"], self.servo_cfg["pan_max"])
            next_tilt = clamp_angle(raw_tilt, self.servo_cfg["tilt_min"], self.servo_cfg["tilt_max"])
            return TurretCommand(pan_deg=next_pan, tilt_deg=next_tilt, laser_on=True, reason="track_profiled")

        self._locked = False
        self._vel_pan = 0.0
        self._vel_tilt = 0.0
        if self._last_seen_ns is None or (state.timestamp_ns - self._last_seen_ns) / 1e9 > self.lost_timeout_s:
            return TurretCommand(current_pose.pan_deg, current_pose.tilt_deg, False, "lost_timeout")
        return TurretCommand(current_pose.pan_deg, current_pose.tilt_deg, False, "hold_brief_miss")
