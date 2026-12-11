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
