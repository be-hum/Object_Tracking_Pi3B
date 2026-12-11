import urllib.request
import numpy as np
from embed_tracker.core.types import Detection, FramePacket, TurretCommand
from embed_tracker.preview.mjpeg import MjpegPreviewServer


def test_mjpeg_preview_server_renders_annotated_snapshot_on_loopback():
    srv = MjpegPreviewServer(host="127.0.0.1", port=0)
    srv.start()
    try:
        img = np.zeros((120, 160, 3), dtype=np.uint8)
        pkt = FramePacket(1, 100, img, 160, 120)
        det = Detection(0.5, 0.5, 12.0, 0.9, (68, 48, 24, 24))
        cmd = TurretCommand(90.0, 90.0, True, "test")
        srv.update(pkt, det, (50, 30, 60, 60), cmd)

        url = f"http://127.0.0.1:{srv.port}/snapshot.jpg"
        data = urllib.request.urlopen(url, timeout=2.0).read()
        assert data[:2] == b"\xff\xd8"
    finally:
        srv.stop()
