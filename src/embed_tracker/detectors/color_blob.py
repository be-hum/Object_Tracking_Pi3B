"""Generic HSV ColorBlobDetector demonstrating framework TargetDetector swappability."""

import cv2
import numpy as np
from embed_tracker.core.interfaces import TargetDetector
from embed_tracker.core.types import Detection, FramePacket


class ColorBlobDetector(TargetDetector):
    def __init__(
        self,
        h_min: int = 100,
        h_max: int = 130,
        s_min: int = 80,
        s_max: int = 255,
        v_min: int = 60,
        v_max: int = 255,
        min_area_px: float = 120.0,
    ):
        self.lower = np.array([h_min, s_min, v_min], dtype=np.uint8)
        self.upper = np.array([h_max, s_max, v_max], dtype=np.uint8)
        self.min_area_px = float(min_area_px)

    def detect(
        self,
        frame: FramePacket,
        roi_hint: tuple[int, int, int, int] | None = None,
    ) -> Detection | None:
        hsv = cv2.cvtColor(frame.image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if area < self.min_area_px:
            return None
        x, y, w, h = cv2.boundingRect(largest)
        return Detection(
            u=(x + 0.5 * w) / max(1, frame.width),
            v=(y + 0.5 * h) / max(1, frame.height),
            radius_px=0.5 * max(w, h),
            confidence=1.0,
            bbox=(x, y, w, h),
        )
