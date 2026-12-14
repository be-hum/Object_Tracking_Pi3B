"""HSV + circularity tennis ball TargetDetector."""

import math
import cv2
import numpy as np
from embed_tracker.core.interfaces import TargetDetector
from embed_tracker.core.types import Detection, FramePacket


class TennisBallDetector(TargetDetector):
    def __init__(
        self,
        h_min: int = 22,
        h_max: int = 75,
        s_min: int = 75,
        s_max: int = 255,
        v_min: int = 60,
        v_max: int = 255,
        min_radius_px: float = 6.0,
        max_radius_px: float = 140.0,
        min_circularity: float = 0.45,
        min_fill_ratio: float = 0.50,
        max_aspect_ratio: float = 1.60,
        use_roi: bool = False,
    ):
        self.lower = np.array([h_min, s_min, v_min], dtype=np.uint8)
        self.upper = np.array([h_max, s_max, v_max], dtype=np.uint8)
        self.min_radius_px = float(min_radius_px)
        self.max_radius_px = float(max_radius_px)
        self.min_circularity = float(min_circularity)
        self.min_fill_ratio = float(min_fill_ratio)
        self.max_aspect_ratio = float(max_aspect_ratio)
        self.use_roi = bool(use_roi)
        self.last_used_roi = False
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))

    def _detect_in_region(
        self,
        bgr: np.ndarray,
        offset_x: int,
        offset_y: int,
        full_w: int,
        full_h: int,
    ) -> Detection | None:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        best_score = -1.0
        best_det: Detection | None = None
        min_area = math.pi * (self.min_radius_px ** 2)

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_area:
                continue
            perim = cv2.arcLength(cnt, True)
            if perim <= 1e-6:
                continue
            circularity = (4.0 * math.pi * area) / (perim * perim)
            if circularity < self.min_circularity:
                continue
            (cx, cy), radius = cv2.minEnclosingCircle(cnt)
            if radius < self.min_radius_px or radius > self.max_radius_px:
                continue
            fill_ratio = area / (math.pi * (radius ** 2))
            if fill_ratio < self.min_fill_ratio:
                continue
            x, y, bw, bh = cv2.boundingRect(cnt)
            if bw <= 0 or bh <= 0 or max(bw / bh, bh / bw) > self.max_aspect_ratio:
                continue
            score = area * (min(1.0, circularity) ** 3) * min(1.0, fill_ratio)
            if score > best_score:
                best_score = score
                abs_cx = float(cx + offset_x)
                abs_cy = float(cy + offset_y)
                best_det = Detection(
                    u=max(0.0, min(1.0, abs_cx / max(1, full_w))),
                    v=max(0.0, min(1.0, abs_cy / max(1, full_h))),
                    radius_px=float(radius),
                    confidence=float(min(1.0, circularity)),
                    bbox=(int(x + offset_x), int(y + offset_y), int(bw), int(bh)),
                )
        return best_det

    def detect(
        self,
        frame: FramePacket,
        roi_hint: tuple[int, int, int, int] | None = None,
    ) -> Detection | None:
        self.last_used_roi = False
        if self.use_roi and roi_hint is not None:
            rx, ry, rw, rh = roi_hint
            x0 = max(0, int(rx))
            y0 = max(0, int(ry))
            x1 = min(frame.width, int(rx + rw))
            y1 = min(frame.height, int(ry + rh))
            min_dim = max(1, int(self.min_radius_px * 2))
            if (x1 - x0) >= min_dim and (y1 - y0) >= min_dim:
                crop = frame.image[y0:y1, x0:x1]
                det = self._detect_in_region(crop, x0, y0, frame.width, frame.height)
                if det is not None:
                    self.last_used_roi = True
                    return det
        return self._detect_in_region(frame.image, 0, 0, frame.width, frame.height)
