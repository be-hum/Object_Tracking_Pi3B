"""On-demand loopback MJPEG/JPEG preview server for calibration and debugging."""

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import urlsplit
import cv2
from embed_tracker.core.types import Detection, FramePacket, TargetState, TurretCommand


def annotate_frame(
    pkt: FramePacket,
    det: Detection | None,
    roi_hint: tuple[int, int, int, int] | None,
    cmd: TurretCommand | None,
    state: TargetState | None = None,
) -> bytes:
    canvas = pkt.image.copy()
    if roi_hint is not None:
        rx, ry, rw, rh = roi_hint
        cv2.rectangle(canvas, (rx, ry), (rx + rw, ry + rh), (255, 200, 0), 1)
    if det is not None:
        cx, cy = int(det.u * pkt.width), int(det.v * pkt.height)
        r = max(4, int(det.radius_px))
        cv2.circle(canvas, (cx, cy), r, (0, 255, 0), 2)
        pct = min(100, max(0, int(round(det.confidence * 100))))
        cv2.putText(
            canvas,
            f"Ball {pct}%",
            (max(4, cx - r), max(16, cy - r - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            1,
        )
    if state is not None and state.visible:
        px, py = int(state.u * pkt.width), int(state.v * pkt.height)
        cv2.drawMarker(canvas, (px, py), (255, 0, 255), cv2.MARKER_CROSS, 14, 2)
    if cmd is not None:
        cv2.putText(
            canvas,
            f"pan={cmd.pan_deg:.1f} tilt={cmd.tilt_deg:.1f} laser={'ON' if cmd.laser_on else 'OFF'}",
            (8, 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
        )
    ok, buf = cv2.imencode(".jpg", canvas, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
    if not ok:
        return b""
    return buf.tobytes()


class MjpegPreviewServer:
    def __init__(self, host: str = "127.0.0.1", port: int = 8088):
        self.host = host
        self._requested_port = int(port)
        self.port = int(port)
        self._lock = threading.Lock()
        self._latest_jpeg: bytes = b""
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def update(
        self,
        pkt: FramePacket,
        det: Detection | None,
        roi_hint: tuple[int, int, int, int] | None,
        cmd: TurretCommand | None,
        state: TargetState | None = None,
    ) -> None:
        jpg = annotate_frame(pkt, det, roi_hint, cmd, state=state)
        if jpg:
            with self._lock:
                self._latest_jpeg = jpg

    def start(self) -> None:
        parent = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt: str, *args: Any) -> None:
                pass

            def do_GET(self) -> None:
                route = urlsplit(self.path).path
                if route == "/snapshot.jpg":
                    with parent._lock:
                        jpg = parent._latest_jpeg
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                elif route == "/stream.mjpg":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    while parent._server is not None:
                        with parent._lock:
                            jpg = parent._latest_jpeg
                        if jpg:
                            try:
                                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                            except Exception:
                                break
                        time.sleep(0.05)
                else:
                    body = b'<html><body><img src="/stream.mjpg"/></body></html>'
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.end_headers()
                    self.wfile.write(body)

        self._server = ThreadingHTTPServer((self.host, self._requested_port), _Handler)
        self.port = int(self._server.server_address[1])
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        srv = self._server
        self._server = None
        if srv is not None:
            srv.shutdown()
            srv.server_close()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
