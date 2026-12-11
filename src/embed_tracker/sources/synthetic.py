"""Deterministic synthetic tennis-ball frame generator for testing & replay."""

import math
import time
import cv2
import numpy as np
from embed_tracker.core.interfaces import FrameSource
from embed_tracker.core.types import FramePacket


class SyntheticSource(FrameSource):
    def __init__(
        self,
        width: int = 640,
        height: int = 480,
        max_frames: int = 120,
        ball_radius: int = 20,
        fps: float = 30.0,
        trajectory: str = "circle",
        noise_std: float = 0.0,
    ):
        self.width = int(width)
        self.height = int(height)
        self.max_frames = int(max_frames)
        self.ball_radius = int(ball_radius)
        self.fps = float(fps)
        self.trajectory = trajectory
        self.noise_std = float(noise_std)
        self._frame_id = 0
        self._started = False
        self._rng = np.random.default_rng(42)

    def start(self) -> None:
        self._frame_id = 0
        self._started = True

    def _ball_center(self, idx: int) -> tuple[int, int]:
        if self.trajectory == "static":
            return int(self.width * 0.65), int(self.height * 0.35)
        if self.trajectory == "linear":
            t = (idx % max(1, self.max_frames)) / max(1, self.max_frames - 1)
            return int(self.width * (0.2 + 0.6 * t)), int(self.height * (0.25 + 0.5 * t))
        angle = 2.0 * math.pi * (idx / 60.0)
        cx = int(self.width * (0.5 + 0.25 * math.cos(angle)))
        cy = int(self.height * (0.5 + 0.22 * math.sin(angle)))
        return cx, cy

    def read(self, timeout_s: float = 1.0) -> FramePacket | None:
        if not self._started or self._frame_id >= self.max_frames:
            return None
        img = np.full((self.height, self.width, 3), 35, dtype=np.uint8)
        cx, cy = self._ball_center(self._frame_id)
        if self.noise_std > 0:
            cx += int(self._rng.normal(0.0, self.noise_std))
            cy += int(self._rng.normal(0.0, self.noise_std))
        # Tennis-ball optic-yellow in BGR: (B=30, G=235, R=215) -> HSV H~32
        cv2.circle(img, (cx, cy), self.ball_radius, (30, 235, 215), -1)
        pkt = FramePacket(
            frame_id=self._frame_id,
            timestamp_ns=time.monotonic_ns(),
            image=img,
            width=self.width,
            height=self.height,
        )
        self._frame_id += 1
        return pkt

    def stop(self) -> None:
        self._started = False
