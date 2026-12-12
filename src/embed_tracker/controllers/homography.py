"""Normalized image (u, v) -> turret (pan_deg, tilt_deg) Homography calibrator."""

import math
from typing import Any
import cv2
import numpy as np
from embed_tracker.actuators.mock import clamp_angle


def _finite_float(val: Any, name: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"Expected numeric {name}: {val!r}")
    f = float(val)
    if not math.isfinite(f):
        raise ValueError(f"Non-finite {name}: {val}")
    return f


def _is_non_degenerate_2d(pts: np.ndarray, min_sv: float = 1e-3) -> bool:
    if len(pts) < 4:
        return False
    centered = pts - np.mean(pts, axis=0, keepdims=True)
    _, sv, _ = np.linalg.svd(centered, full_matrices=False)
    if len(sv) < 2 or sv[1] < min_sv:
        return False
    # For minimal 4-point fits, reject if any 3 of 4 points are nearly collinear.
    if len(pts) == 4:
        for skip in range(4):
            tri = np.delete(pts, skip, axis=0)
            area2 = abs(
                (tri[1, 0] - tri[0, 0]) * (tri[2, 1] - tri[0, 1])
                - (tri[1, 1] - tri[0, 1]) * (tri[2, 0] - tri[0, 0])
            )
            if area2 < 1e-4:
                return False
    return True


class TurretCalibrator:
    def __init__(self, points: list[dict[str, Any]] | None = None):
        self.points: list[dict[str, float]] = []
        self.homography: np.ndarray | None = None
        self._src: np.ndarray | None = None
        self._residuals: np.ndarray | None = None
        if points:
            self.set_points(points)

    def set_points(self, points: list[dict[str, Any]]) -> None:
        cleaned = [
            {
                "u": _finite_float(p["u"], "u"),
                "v": _finite_float(p["v"], "v"),
                "pan": _finite_float(p["pan"], "pan"),
                "tilt": _finite_float(p["tilt"], "tilt"),
            }
            for p in points
        ]
        self.points = cleaned
        self._fit()

    def upsert_point(self, u: float, v: float, pan: float, tilt: float, tol_deg: float = 0.5) -> None:
        fu = _finite_float(u, "u")
        fv = _finite_float(v, "v")
        fpan = _finite_float(pan, "pan")
        ftilt = _finite_float(tilt, "tilt")
        for p in self.points:
            if abs(p["pan"] - fpan) <= tol_deg and abs(p["tilt"] - ftilt) <= tol_deg:
                p["u"], p["v"], p["pan"], p["tilt"] = fu, fv, fpan, ftilt
                self._fit()
                return
        self.points.append({"u": fu, "v": fv, "pan": fpan, "tilt": ftilt})
        self._fit()

    def _deduped_points(self) -> list[dict[str, float]]:
        unique: list[dict[str, float]] = []
        for p in self.points:
            if any(abs(p["u"] - q["u"]) < 1e-4 and abs(p["v"] - q["v"]) < 1e-4 for q in unique):
                continue
            unique.append(p)
        return unique

    def _fit(self) -> None:
        self.homography = None
        self._src = None
        self._residuals = None
        pts = self._deduped_points()
        if len(pts) < 4:
            return
        src = np.array([[p["u"], p["v"]] for p in pts], dtype=np.float64)
        dst = np.array([[p["pan"], p["tilt"]] for p in pts], dtype=np.float64)
        if not _is_non_degenerate_2d(src, min_sv=1e-3) or not _is_non_degenerate_2d(dst, min_sv=0.5):
            return
        H, _ = cv2.findHomography(src, dst, 0)
        if H is None or not np.isfinite(H).all():
            return
        if abs(float(np.linalg.det(H))) <= 1e-6:
            return
        base = cv2.perspectiveTransform(src.reshape(-1, 1, 2), H).reshape(-1, 2)
        if np.isfinite(base).all():
            self._src = src
            self._residuals = dst - base
        self.homography = H

    @property
    def is_calibrated(self) -> bool:
        return self.homography is not None

    def predict(self, u: float, v: float, servo_cfg: dict[str, Any]) -> tuple[float, float]:
        fu = _finite_float(u, "u")
        fv = _finite_float(v, "v")
        u_c = max(0.0, min(1.0, fu))
        v_c = max(0.0, min(1.0, fv))
        if self.homography is not None:
            pts = np.array([[[u_c, v_c]]], dtype=np.float64)
            mapped = cv2.perspectiveTransform(pts, self.homography)[0][0]
            if np.isfinite(mapped).all():
                pan_val, tilt_val = float(mapped[0]), float(mapped[1])
                if self._src is not None and self._residuals is not None:
                    d2 = np.sum((self._src - np.array([u_c, v_c], dtype=np.float64)) ** 2, axis=1) + 0.001
                    w = 1.0 / d2
                    corr = (w[:, None] * self._residuals).sum(axis=0) / np.sum(w)
                    pan_val += float(corr[0])
                    tilt_val += float(corr[1])
                pan = clamp_angle(pan_val, servo_cfg["pan_min"], servo_cfg["pan_max"])
                tilt = clamp_angle(tilt_val, servo_cfg["tilt_min"], servo_cfg["tilt_max"])
                return pan, tilt

        # Safe linear fallback around configured center/horizon when uncalibrated
        pan_span = float(servo_cfg["pan_max"]) - float(servo_cfg["pan_min"])
        tilt_span = float(servo_cfg["tilt_max"]) - float(servo_cfg["tilt_min"])
        pan = float(servo_cfg["pan_center"]) + (u_c - 0.5) * pan_span * 0.8
        if float(servo_cfg["tilt_center"]) <= float(servo_cfg["tilt_min"]) + 1e-6:
            tilt = float(servo_cfg["tilt_min"]) + v_c * tilt_span
        else:
            tilt = float(servo_cfg["tilt_center"]) + (0.5 - v_c) * tilt_span * 0.8
        return (
            clamp_angle(pan, servo_cfg["pan_min"], servo_cfg["pan_max"]),
            clamp_angle(tilt, servo_cfg["tilt_min"], servo_cfg["tilt_max"]),
        )
