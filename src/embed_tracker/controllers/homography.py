"""Normalized image (u, v) -> turret (pan_deg, tilt_deg) Homography calibrator."""

from typing import Any
import cv2
import numpy as np
from embed_tracker.actuators.mock import clamp_angle


class TurretCalibrator:
    def __init__(self, points: list[dict[str, Any]] | None = None):
        self.points: list[dict[str, float]] = []
        self.homography: np.ndarray | None = None
        if points:
            self.set_points(points)

    def set_points(self, points: list[dict[str, Any]]) -> None:
        self.points = [
            {
                "u": float(p["u"]),
                "v": float(p["v"]),
                "pan": float(p["pan"]),
                "tilt": float(p["tilt"]),
            }
            for p in points
        ]
        self._fit()

    def upsert_point(self, u: float, v: float, pan: float, tilt: float, tol_deg: float = 0.5) -> None:
        for p in self.points:
            if abs(p["pan"] - pan) <= tol_deg and abs(p["tilt"] - tilt) <= tol_deg:
                p["u"], p["v"], p["pan"], p["tilt"] = float(u), float(v), float(pan), float(tilt)
                self._fit()
                return
        self.points.append({"u": float(u), "v": float(v), "pan": float(pan), "tilt": float(tilt)})
        self._fit()

    def _fit(self) -> None:
        self.homography = None
        if len(self.points) < 4:
            return
        src = np.array([[p["u"], p["v"]] for p in self.points], dtype=np.float64)
        dst = np.array([[p["pan"], p["tilt"]] for p in self.points], dtype=np.float64)
        if np.ptp(src[:, 0]) < 1e-3 or np.ptp(src[:, 1]) < 1e-3:
            return
        method = cv2.RANSAC if len(self.points) >= 6 else 0
        H, _ = cv2.findHomography(src, dst, method, 2.0)
        if H is not None and np.isfinite(H).all():
            self.homography = H

    @property
    def is_calibrated(self) -> bool:
        return self.homography is not None

    def predict(self, u: float, v: float, servo_cfg: dict[str, Any]) -> tuple[float, float]:
        u_c = max(0.0, min(1.0, float(u)))
        v_c = max(0.0, min(1.0, float(v)))
        if self.homography is not None:
            pts = np.array([[[u_c, v_c]]], dtype=np.float64)
            mapped = cv2.perspectiveTransform(pts, self.homography)[0][0]
            if np.isfinite(mapped).all():
                pan = clamp_angle(float(mapped[0]), servo_cfg["pan_min"], servo_cfg["pan_max"])
                tilt = clamp_angle(float(mapped[1]), servo_cfg["tilt_min"], servo_cfg["tilt_max"])
                return pan, tilt

        # Safe linear fallback around configured center when uncalibrated
        pan_span = float(servo_cfg["pan_max"]) - float(servo_cfg["pan_min"])
        tilt_span = float(servo_cfg["tilt_max"]) - float(servo_cfg["tilt_min"])
        pan = float(servo_cfg["pan_center"]) + (u_c - 0.5) * pan_span * 0.8
        tilt = float(servo_cfg["tilt_center"]) + (0.5 - v_c) * tilt_span * 0.8
        return (
            clamp_angle(pan, servo_cfg["pan_min"], servo_cfg["pan_max"]),
            clamp_angle(tilt, servo_cfg["tilt_min"], servo_cfg["tilt_max"]),
        )
