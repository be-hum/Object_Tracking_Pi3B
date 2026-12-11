"""In-memory mock actuator for hardware-free unit and pipeline testing."""

import math
from typing import Any
from embed_tracker.core.interfaces import TurretActuator
from embed_tracker.core.types import TurretCommand, TurretPose


def clamp_angle(value: float, lo: float, hi: float) -> float:
    fval = float(value)
    if not math.isfinite(fval):
        raise ValueError(f"Non-finite angle: {value}")
    return max(float(lo), min(float(hi), fval))


class MockActuator(TurretActuator):
    def __init__(self, servo_cfg: dict[str, Any]):
        self.servo_cfg = dict(servo_cfg)
        self.armed = False
        self.released = False
        self.current_pose = TurretPose(
            pan_deg=float(servo_cfg["pan_center"]),
            tilt_deg=float(servo_cfg["tilt_center"]),
            laser_on=False,
        )
        self.history: list[TurretPose] = []

    def initialize(self) -> None:
        self.released = False
        self.armed = False
        self.current_pose = TurretPose(
            pan_deg=float(self.servo_cfg["pan_center"]),
            tilt_deg=float(self.servo_cfg["tilt_center"]),
            laser_on=False,
        )
        self.history.clear()

    def set_armed(self, armed: bool) -> None:
        self.armed = bool(armed)
        if not self.armed:
            self.current_pose = TurretPose(
                self.current_pose.pan_deg,
                self.current_pose.tilt_deg,
                False,
            )

    def apply(self, cmd: TurretCommand) -> TurretPose:
        self.released = False
        pan = clamp_angle(cmd.pan_deg, self.servo_cfg["pan_min"], self.servo_cfg["pan_max"])
        tilt = clamp_angle(cmd.tilt_deg, self.servo_cfg["tilt_min"], self.servo_cfg["tilt_max"])
        laser = bool(cmd.laser_on) and self.armed
        self.current_pose = TurretPose(pan_deg=pan, tilt_deg=tilt, laser_on=laser)
        self.history.append(self.current_pose)
        return self.current_pose

    def release(self) -> None:
        self.released = True
        self.current_pose = TurretPose(
            self.current_pose.pan_deg,
            self.current_pose.tilt_deg,
            False,
        )

    def emergency_stop(self) -> None:
        self.armed = False
        self.release()
