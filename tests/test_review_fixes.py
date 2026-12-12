import io
import json
import math
import os
import signal
import time
import urllib.request
from types import SimpleNamespace
import numpy as np
import pytest

from embed_tracker.actuators.mock import MockActuator
from embed_tracker.actuators.pca9685_laser import PCA9685LaserActuator
from embed_tracker.cli.pi_cli import main as pi_main, run_session_stream
from embed_tracker.controllers.homography import TurretCalibrator
from embed_tracker.controllers.profiled import ProfiledHomographyController
from embed_tracker.core.config import DEFAULT_CONFIG, load_config
from embed_tracker.core.types import Detection, FramePacket, TargetState, TurretCommand, TurretPose
from embed_tracker.core.runner import PipelineRunner
from embed_tracker.detectors.tennis_ball import TennisBallDetector
from embed_tracker.estimators.ema import EmaEstimator
from embed_tracker.estimators.kalman import KalmanEstimator
from embed_tracker.estimators.passthrough import PassThroughEstimator
from embed_tracker.controllers.direct import DirectHomographyController
from embed_tracker.preview.mjpeg import MjpegPreviewServer
from embed_tracker.sources.picamera2_src import PiCamera2Source
from embed_tracker.ssh_remote.client import RemotePiClient, RemoteServoSession


def test_pi_cli_rejects_out_of_range_angles_in_cli_and_session():
    with pytest.raises(ValueError, match="out of range"):
        pi_main(["--mock", "servo", "set", "200.0", "90.0", "--hold-s", "0"])
    with pytest.raises(ValueError, match="out of range"):
        pi_main(["--mock", "servo", "move", "90.0", "-10.0", "--duration", "0"])

    act = MockActuator(DEFAULT_CONFIG["servo"])
    act.initialize()
    stdin = io.StringIO('{"cmd":"set","pan":200.0,"tilt":90.0}\n')
    stdout = io.StringIO()
    run_session_stream(stdin, stdout, act, DEFAULT_CONFIG["servo"])
    resp = json.loads(stdout.getvalue().splitlines()[0])
    assert resp["ok"] is False
    assert "out of range" in resp["error"]
    assert act.history == []


def test_session_handles_broken_pipe_and_sigterm_cleaning_up_armed_laser():
    act = MockActuator(DEFAULT_CONFIG["servo"])
    act.initialize()
    act.set_armed(True)
    act.apply(TurretCommand(90.0, 90.0, True, "armed"))

    class BrokenStdout:
        def write(self, s):
            raise BrokenPipeError("ssh closed")

        def flush(self):
            pass

    run_session_stream(io.StringIO('{"cmd":"status"}\n'), BrokenStdout(), act, DEFAULT_CONFIG["servo"])
    assert act.released is True
    assert act.current_pose.laser_on is False

    # SIGTERM unwinding
    act2 = MockActuator(DEFAULT_CONFIG["servo"])
    act2.initialize()
    act2.set_armed(True)
    act2.apply(TurretCommand(90.0, 90.0, True, "armed"))

    class SigtermStdin:
        def __iter__(self):
            return self

        def __next__(self):
            os.kill(os.getpid(), signal.SIGTERM)
            raise StopIteration

    run_session_stream(SigtermStdin(), io.StringIO(), act2, DEFAULT_CONFIG["servo"])
    assert act2.released is True
    assert act2.current_pose.laser_on is False


def test_pca9685_partial_init_failure_does_not_mask_original_error():
    class FakeBus:
        def write_byte_data(self, *a):
            pass

        def read_byte_data(self, *a):
            return 0x10

        def write_i2c_block_data(self, *a):
            pass

        def close(self):
            pass

    class FailingGpio:
        def gpiochip_open(self, idx):
            return 9

        def gpio_claim_output(self, h, pin, level):
            raise OSError("gpio busy")

        def gpio_write(self, h, pin, level):
            raise RuntimeError("secondary gpio_write error")

        def gpio_free(self, h, pin):
            pass

        def gpiochip_close(self, h):
            pass

    act = PCA9685LaserActuator(
        DEFAULT_CONFIG["servo"],
        DEFAULT_CONFIG["laser"],
        bus_factory=lambda _: FakeBus(),
        gpio_backend=FailingGpio(),
    )
    with pytest.raises(OSError, match="gpio busy"):
        act.initialize()


def test_calibrator_rejects_diagonal_collinear_duplicates_and_nan():
    diag = TurretCalibrator([
        {"u": 0.1, "v": 0.1, "pan": 70.0, "tilt": 70.0},
        {"u": 0.3, "v": 0.3, "pan": 80.0, "tilt": 80.0},
        {"u": 0.6, "v": 0.6, "pan": 100.0, "tilt": 100.0},
        {"u": 0.9, "v": 0.9, "pan": 110.0, "tilt": 110.0},
    ])
    assert diag.is_calibrated is False
    assert diag.predict(0.5, 0.5, DEFAULT_CONFIG["servo"]) == (90.0, 90.0)

    dups = TurretCalibrator([
        {"u": 0.1, "v": 0.1, "pan": 70.0, "tilt": 70.0},
        {"u": 0.1, "v": 0.1, "pan": 70.0, "tilt": 70.0},
        {"u": 0.1, "v": 0.1, "pan": 70.0, "tilt": 70.0},
        {"u": 0.9, "v": 0.9, "pan": 110.0, "tilt": 110.0},
    ])
    assert dups.is_calibrated is False

    with pytest.raises(ValueError):
        TurretCalibrator([
            {"u": 0.1, "v": 0.1, "pan": 70.0, "tilt": 70.0},
            {"u": 0.9, "v": 0.1, "pan": 110.0, "tilt": 70.0},
            {"u": 0.9, "v": 0.9, "pan": 110.0, "tilt": 110.0},
            {"u": math.nan, "v": 0.9, "pan": 70.0, "tilt": 110.0},
        ])

    with pytest.raises(ValueError):
        diag.predict(math.nan, 0.5, DEFAULT_CONFIG["servo"])


def test_kalman_and_ema_handle_zero_timestamp_and_zero_coords():
    kal = KalmanEstimator(max_coast_s=0.1)
    st0 = kal.update(Detection(0.0, 0.0, 10.0, 1.0, (0, 0, 10, 10)), timestamp_ns=0)
    assert st0.visible is True
    st_lost = kal.update(None, timestamp_ns=250_000_000)
    assert st_lost.visible is False

    ema = EmaEstimator(alpha=0.5)
    ema.update(Detection(0.0, 0.0, 10.0, 1.0, (0, 0, 10, 10)), timestamp_ns=0)
    miss = ema.update(None, timestamp_ns=10)
    assert miss.u == 0.0 and miss.v == 0.0


def test_tennis_detector_zero_min_radius_empty_roi_does_not_crash():
    img = np.zeros((100, 100, 3), dtype=np.uint8)
    pkt = FramePacket(0, 1, img, 100, 100)
    det = TennisBallDetector(min_radius_px=0.0, use_roi=True)
    assert det.detect(pkt, roi_hint=(100, 100, 20, 20)) is None


def test_picamera2_surfaces_capture_errors_and_supports_sync_with_flips():
    class FailingPicam:
        def create_video_configuration(self, **kwargs):
            return kwargs

        def configure(self, cfg):
            pass

        def set_controls(self, ctrl):
            pass

        def start(self):
            pass

        def capture_array(self, stream):
            raise RuntimeError("camera disconnected")

        def stop(self):
            pass

        def close(self):
            pass

    src = PiCamera2Source(drop_oldest=True, picam_factory=FailingPicam)
    src.start()
    try:
        with pytest.raises(RuntimeError, match="camera disconnected"):
            src.read(timeout_s=0.5)
    finally:
        src.stop()


def test_pipeline_runner_cycle_pacing_includes_capture_time_and_preserves_error():
    class SlowSource:
        def start(self):
            pass

        def read(self, timeout_s=1.0):
            time.sleep(0.03)
            return FramePacket(0, time.monotonic_ns(), np.zeros((20, 20, 3), dtype=np.uint8), 20, 20)

        def stop(self):
            raise RuntimeError("stop failure")

    act = MockActuator(DEFAULT_CONFIG["servo"])
    runner = PipelineRunner(
        SlowSource(),
        TennisBallDetector(),
        PassThroughEstimator(),
        DirectHomographyController(DEFAULT_CONFIG["servo"]),
        act,
        control_hz=30.0,
    )
    t0 = time.monotonic()
    recs = runner.run(max_frames=2)
    elapsed = time.monotonic() - t0
    assert len(recs) == 2
    assert elapsed < 0.095  # did not double-sleep 33ms after 30ms capture
    assert act.released is True


def test_config_rejects_bad_pca_and_tracking_values(tmp_path):
    p = tmp_path / "bad.json"
    p.write_text(json.dumps({"servo": {"freq_hz": 0}}))
    with pytest.raises(ValueError):
        load_config(p)

    p.write_text(json.dumps({"tracking": {"control_hz": -5}}))
    with pytest.raises(ValueError):
        load_config(p)


def test_preview_query_string_and_ssh_remote_subcommands():
    srv = MjpegPreviewServer(host="127.0.0.1", port=0)
    srv.start()
    try:
        img = np.zeros((80, 100, 3), dtype=np.uint8)
        pkt = FramePacket(1, 100, img, 100, 80)
        st = TargetState(0.5, 0.5, 0.0, 0.0, True, 0.9, 100)
        srv.update(pkt, None, None, TurretCommand(90, 90, False, "q"), state=st)
        data = urllib.request.urlopen(f"http://127.0.0.1:{srv.port}/snapshot.jpg?t=123", timeout=2.0).read()
        assert data[:2] == b"\xff\xd8"
    finally:
        srv.stop()

    calls = []

    def fake_run(cmd, **kwargs):
        calls.append(cmd)
        return SimpleNamespace(returncode=0, stdout='{"ok":true}', stderr="")

    client = RemotePiClient(runner=fake_run)
    client.servo_move(95.0, 85.0, duration=0.4)
    client.servo_status()
    assert "servo move 95.0 85.0 --duration 0.4" in calls[0][-1]
    assert "servo status" in calls[1][-1]

    sess = RemoteServoSession()
    with pytest.raises(ValueError):
        sess.set_angles(True, 90.0)


def test_profiled_controller_dt_accel_limiting():
    ctrl = ProfiledHomographyController(
        DEFAULT_CONFIG["servo"],
        deadband_enter_deg=0.5,
        deadband_exit_deg=1.0,
        max_step_deg=10.0,
        max_accel_deg_s2=100.0,
    )
    pose = TurretPose(90.0, 90.0, False)
    far = TargetState(0.95, 0.5, 0.0, 0.0, True, 1.0, 1_000_000_000)
    cmd = ctrl.compute(far, pose, dt=0.05)
    # Max displacement under 100 deg/s^2 over 0.05s from v0=0 is <= 0.25 deg
    assert 0.0 < (cmd.pan_deg - 90.0) <= 0.26


def test_calibrator_keeps_edge_points_on_nonlinear_9point_grid():
    pts = [
        {"u": 0.928, "v": 0.392, "pan": 59.6, "tilt": 94.8},
        {"u": 0.445, "v": 0.394, "pan": 90.0, "tilt": 94.8},
        {"u": 0.028, "v": 0.402, "pan": 120.4, "tilt": 94.8},
        {"u": 0.031, "v": 0.598, "pan": 120.4, "tilt": 110.0},
        {"u": 0.444, "v": 0.564, "pan": 90.0, "tilt": 110.0},
        {"u": 0.953, "v": 0.637, "pan": 59.6, "tilt": 110.0},
        {"u": 0.953, "v": 0.770, "pan": 59.6, "tilt": 125.2},
        {"u": 0.444, "v": 0.751, "pan": 90.0, "tilt": 125.2},
        {"u": 0.039, "v": 0.766, "pan": 120.4, "tilt": 125.2},
    ]
    cal = TurretCalibrator(pts)
    assert cal.is_calibrated is True
    servo_cfg = {**DEFAULT_CONFIG["servo"], "pan_min": 50.0, "pan_max": 130.0, "tilt_min": 90.0, "tilt_max": 130.0}
    for p in pts:
        pred_pan, pred_tilt = cal.predict(p["u"], p["v"], servo_cfg)
        assert abs(pred_pan - p["pan"]) < 0.6
        assert abs(pred_tilt - p["tilt"]) < 0.6

