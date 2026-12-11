import time
import numpy as np
from embed_tracker.sources.picamera2_src import PiCamera2Source


class FakeSlowConsumerPicam:
    def __init__(self):
        self.counter = 0

    def create_video_configuration(self, **kwargs):
        return kwargs

    def configure(self, cfg):
        pass

    def set_controls(self, ctrl):
        pass

    def start(self):
        pass

    def capture_array(self, stream):
        self.counter += 1
        val = min(255, self.counter)
        time.sleep(0.002)
        return np.full((60, 80, 3), val, dtype=np.uint8)

    def stop(self):
        pass

    def close(self):
        pass


def test_picamera2_drop_oldest_returns_latest_frame_without_queue_backlog():
    src = PiCamera2Source(size=(80, 60), fps=120, drop_oldest=True, picam_factory=FakeSlowConsumerPicam)
    src.start()
    time.sleep(0.035)
    pkt1 = src.read(timeout_s=0.5)
    time.sleep(0.035)
    pkt2 = src.read(timeout_s=0.5)
    src.stop()

    assert pkt1 is not None and pkt2 is not None
    assert pkt2.frame_id > pkt1.frame_id + 1


import cv2
from embed_tracker.core.types import FramePacket
from embed_tracker.detectors.tennis_ball import TennisBallDetector


def test_detector_uses_roi_when_hit_and_falls_back_when_ball_jumps_outside_roi():
    img = np.full((240, 320, 3), 35, dtype=np.uint8)
    # Ball near bottom-right corner; ROI hint near top-left -> forces fallback
    cv2.circle(img, (280, 200), 16, (30, 235, 215), -1)
    pkt = FramePacket(frame_id=1, timestamp_ns=1, image=img, width=320, height=240)

    det_engine = TennisBallDetector(use_roi=True)
    det = det_engine.detect(pkt, roi_hint=(-20, -10, 80, 80))
    assert det is not None
    assert det_engine.last_used_roi is False
    assert abs(det.u - (280 / 320)) < 0.03

    det2 = det_engine.detect(pkt, roi_hint=(240, 160, 80, 80))
    assert det2 is not None
    assert det_engine.last_used_roi is True

