"""OpenCV video file FrameSource."""

import time
import cv2
from embed_tracker.core.interfaces import FrameSource
from embed_tracker.core.types import FramePacket


class VideoFileSource(FrameSource):
    def __init__(self, path: str):
        self.path = path
        self._cap: cv2.VideoCapture | None = None
        self._frame_id = 0

    def start(self) -> None:
        self._cap = cv2.VideoCapture(self.path)
        if not self._cap.isOpened():
            raise RuntimeError(f"Failed to open video file: {self.path}")
        self._frame_id = 0

    def read(self, timeout_s: float = 1.0) -> FramePacket | None:
        if self._cap is None:
            return None
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return None
        h, w = frame.shape[:2]
        pkt = FramePacket(
            frame_id=self._frame_id,
            timestamp_ns=time.monotonic_ns(),
            image=frame,
            width=w,
            height=h,
        )
        self._frame_id += 1
        return pkt

    def stop(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
