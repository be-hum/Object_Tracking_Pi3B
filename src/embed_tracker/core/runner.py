"""Main tracking pipeline runner with timing, RSS profiling, and fail-safe cleanup."""

import json
import resource
import time
from pathlib import Path
from typing import Any, Callable
from embed_tracker.core.interfaces import (
    FrameSource,
    StateEstimator,
    TargetDetector,
    TurretActuator,
    TurretController,
)
from embed_tracker.core.types import CycleMetrics, Detection, FramePacket, TurretPose


def _rss_mb() -> float:
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0


def _compute_roi_hint(det: Detection | None, width: int, height: int, scale: float = 2.6) -> tuple[int, int, int, int] | None:
    if det is None:
        return None
    _, _, bw, bh = det.bbox
    half = max(32, int(max(bw, bh) * scale * 0.5))
    cx = int(det.u * width)
    cy = int(det.v * height)
    x0 = max(0, cx - half)
    y0 = max(0, cy - half)
    x1 = min(width, cx + half)
    y1 = min(height, cy + half)
    if x1 <= x0 or y1 <= y0:
        return None
    return (x0, y0, x1 - x0, y1 - y0)


class PipelineRunner:
    def __init__(
        self,
        source: FrameSource,
        detector: TargetDetector,
        estimator: StateEstimator,
        controller: TurretController,
        actuator: TurretActuator,
        control_hz: float = 30.0,
        metrics_path: str | Path | None = None,
        armed: bool = False,
        preview_callback: Callable[[FramePacket, Detection | None, tuple[int, int, int, int] | None, Any], None] | None = None,
    ):
        self.source = source
        self.detector = detector
        self.estimator = estimator
        self.controller = controller
        self.actuator = actuator
        self.control_hz = max(1.0, float(control_hz))
        self.metrics_path = Path(metrics_path) if metrics_path else None
        self.armed = bool(armed)
        self.preview_callback = preview_callback
        self._stop_requested = False

    def request_stop(self) -> None:
        self._stop_requested = True

    def run(self, max_frames: int | None = None, duration_s: float | None = None) -> list[CycleMetrics]:
        records: list[CycleMetrics] = []
        period_s = 1.0 / self.control_hz
        metrics_file = None
        last_det: Detection | None = None

        self.actuator.initialize()
        try:
            self.actuator.set_armed(self.armed)
            self.estimator.reset()
            self.source.start()

            if self.metrics_path is not None:
                self.metrics_path.parent.mkdir(parents=True, exist_ok=True)
                metrics_file = self.metrics_path.open("w", encoding="utf-8")

            start_t = time.monotonic()
            prev_tick = start_t
            pose: TurretPose = getattr(self.actuator, "current_pose", TurretPose(90.0, 90.0, False))

            while not self._stop_requested:
                if max_frames is not None and len(records) >= max_frames:
                    break
                if duration_s is not None and (time.monotonic() - start_t) >= duration_s:
                    break

                t0 = time.monotonic_ns()
                cycle_start_s = time.monotonic()
                pkt = self.source.read(timeout_s=0.5)
                if pkt is None:
                    break
                t1 = time.monotonic_ns()

                roi_hint = _compute_roi_hint(last_det, pkt.width, pkt.height)
                det = self.detector.detect(pkt, roi_hint=roi_hint)
                last_det = det
                t2 = time.monotonic_ns()

                now_s = time.monotonic()
                dt = max(1e-4, now_s - prev_tick)
                prev_tick = now_s

                state = self.estimator.update(det, pkt.timestamp_ns)
                prev_pan, prev_tilt = pose.pan_deg, pose.tilt_deg
                cmd = self.controller.compute(state, pose, dt)
                pose = self.actuator.apply(cmd)
                t3 = time.monotonic_ns()

                if self.preview_callback is not None:
                    try:
                        self.preview_callback(pkt, det, roi_hint, cmd, state)
                    except TypeError:
                        self.preview_callback(pkt, det, roi_hint, cmd)

                delta = abs(pose.pan_deg - prev_pan) + abs(pose.tilt_deg - prev_tilt)
                metric = CycleMetrics(
                    frame_id=pkt.frame_id,
                    capture_ms=(t1 - t0) / 1e6,
                    detect_ms=(t2 - t1) / 1e6,
                    control_ms=(t3 - t2) / 1e6,
                    e2e_ms=(t3 - pkt.timestamp_ns) / 1e6,
                    rss_mb=_rss_mb(),
                    target_u=det.u if det else None,
                    target_v=det.v if det else None,
                    pan_deg=pose.pan_deg,
                    tilt_deg=pose.tilt_deg,
                    servo_delta_deg=delta,
                    laser_on=pose.laser_on,
                )
                records.append(metric)
                if metrics_file is not None:
                    metrics_file.write(json.dumps(metric.to_dict()) + "\n")

                elapsed = time.monotonic() - cycle_start_s
                if elapsed < period_s:
                    time.sleep(period_s - elapsed)
        finally:
            if metrics_file is not None:
                metrics_file.close()
            try:
                self.source.stop()
            except Exception:
                pass
            self.actuator.emergency_stop()

        return records
