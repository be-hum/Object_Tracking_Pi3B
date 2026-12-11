"""Raspberry Pi Camera V2 FrameSource with optional drop-oldest slot=1 capture thread."""

import threading
import time
from typing import Any
import cv2
from embed_tracker.core.interfaces import FrameSource
from embed_tracker.core.types import FramePacket


class PiCamera2Source(FrameSource):
    def __init__(
        self,
        size: tuple[int, int] = (640, 480),
        fps: int = 30,
        hflip: bool = False,
        vflip: bool = False,
        drop_oldest: bool = False,
        picam_factory: Any = None,
    ):
        self.size = (int(size[0]), int(size[1]))
        self.fps = int(fps)
        self.hflip = bool(hflip)
        self.vflip = bool(vflip)
        self.drop_oldest = bool(drop_oldest)
        self._picam_factory = picam_factory
        self._picam: Any = None
        self._frame_id = 0
        self._cond = threading.Condition()
        self._latest: FramePacket | None = None
        self._running = False
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._picam_factory is None:
            from picamera2 import Picamera2  # type: ignore
            self._picam_factory = Picamera2
        self._picam = self._picam_factory()
        cfg = self._picam.create_video_configuration(
            main={"size": self.size, "format": "RGB888"},
            buffer_count=2,
        )
        self._picam.configure(cfg)
        frame_us = int(1_000_000 / max(1, self.fps))
        self._picam.set_controls({"FrameDurationLimits": (frame_us, frame_us)})
        self._picam.start()
        self._frame_id = 0
        self._latest = None

        if self.drop_oldest:
            self._running = True
            self._thread = threading.Thread(target=self._capture_loop, daemon=True)
            self._thread.start()

    def _capture_once(self) -> FramePacket:
        # Picamera2 format "RGB888" stores BGR byte order directly for OpenCV.
        bgr = self._picam.capture_array("main")
        if self.hflip and self.vflip:
            bgr = cv2.flip(bgr, -1)
        elif self.hflip:
            bgr = cv2.flip(bgr, 1)
        elif self.vflip:
            bgr = cv2.flip(bgr, 0)
        h, w = bgr.shape[:2]
        pkt = FramePacket(
            frame_id=self._frame_id,
            timestamp_ns=time.monotonic_ns(),
            image=bgr,
            width=w,
            height=h,
        )
        self._frame_id += 1
        return pkt

    def _capture_loop(self) -> None:
        while self._running and self._picam is not None:
            pkt = self._capture_once()
            with self._cond:
                self._latest = pkt
                self._cond.notify_all()

    def read(self, timeout_s: float = 1.0) -> FramePacket | None:
        if self._picam is None:
            return None
        if not self.drop_oldest:
            return self._capture_once()
        with self._cond:
            if self._latest is None:
                self._cond.wait(timeout=timeout_s)
            pkt = self._latest
            self._latest = None
            return pkt

    def stop(self) -> None:
        self._running = False
        with self._cond:
            self._cond.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._picam is not None:
            try:
                self._picam.stop()
            finally:
                try:
                    self._picam.close()
                except Exception:
                    pass
                self._picam = None
