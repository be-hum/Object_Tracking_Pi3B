"""Onboard Raspberry Pi CLI for servo control, JSON-line session, calibration, and tracking."""

import argparse
from contextlib import contextmanager
import json
import math
from pathlib import Path
import signal
import sys
import time
from typing import Any, Iterator, TextIO
from embed_tracker.actuators.mock import MockActuator
from embed_tracker.actuators.pca9685_laser import PCA9685LaserActuator
from embed_tracker.core.config import load_config
from embed_tracker.core.interfaces import TurretActuator
from embed_tracker.core.registry import build_default_registry
from embed_tracker.core.runner import PipelineRunner
from embed_tracker.core.types import TurretCommand


class _TerminationSignal(BaseException):
    """Raised by SIGINT/SIGTERM handler to unwind try/finally hardware cleanup."""


@contextmanager
def _termination_guard() -> Iterator[None]:
    prev_int = signal.getsignal(signal.SIGINT)
    prev_term = signal.getsignal(signal.SIGTERM)

    def _raise_term(signum: int, frame: Any) -> None:
        raise _TerminationSignal(f"Received signal {signum}")

    signal.signal(signal.SIGINT, _raise_term)
    signal.signal(signal.SIGTERM, _raise_term)
    try:
        yield
    finally:
        signal.signal(signal.SIGINT, prev_int)
        signal.signal(signal.SIGTERM, prev_term)


def _validate_target_angles(pan: Any, tilt: Any, servo_cfg: dict[str, Any]) -> tuple[float, float]:
    for name, val in (("pan", pan), ("tilt", tilt)):
        if isinstance(val, bool) or not isinstance(val, (int, float)):
            raise ValueError(f"Expected numeric {name}: {val!r}")
        if not math.isfinite(float(val)):
            raise ValueError(f"Non-finite {name}: {val}")
    fpan = float(pan)
    ftilt = float(tilt)
    if not (float(servo_cfg["pan_min"]) <= fpan <= float(servo_cfg["pan_max"])):
        raise ValueError(
            f"pan {fpan} out of range [{servo_cfg['pan_min']}, {servo_cfg['pan_max']}]"
        )
    if not (float(servo_cfg["tilt_min"]) <= ftilt <= float(servo_cfg["tilt_max"])):
        raise ValueError(
            f"tilt {ftilt} out of range [{servo_cfg['tilt_min']}, {servo_cfg['tilt_max']}]"
        )
    return fpan, ftilt


def _build_actuator(cfg: dict[str, Any], mock: bool = False) -> TurretActuator:
    if mock:
        return MockActuator(cfg["servo"])
    return PCA9685LaserActuator(cfg["servo"], cfg["laser"])


def run_session_stream(
    stdin: TextIO,
    stdout: TextIO,
    actuator: TurretActuator,
    servo_cfg: dict[str, Any],
) -> None:
    try:
        with _termination_guard():
            for raw in stdin:
                line = raw.strip()
                if not line:
                    continue
                try:
                    req = json.loads(
                        line,
                        parse_constant=lambda c: (_ for _ in ()).throw(ValueError(f"Invalid constant: {c}")),
                    )
                    if not isinstance(req, dict):
                        raise ValueError("Session request must be a JSON object")
                    cmd = req.get("cmd")
                    if cmd == "set":
                        pan, tilt = _validate_target_angles(req.get("pan"), req.get("tilt"), servo_cfg)
                        pose = actuator.apply(
                            TurretCommand(
                                pan_deg=pan,
                                tilt_deg=tilt,
                                laser_on=actuator.current_pose.laser_on,  # type: ignore[attr-defined]
                                reason="session_set",
                            )
                        )
                        resp = {"ok": True, "pan": pose.pan_deg, "tilt": pose.tilt_deg, "laser_on": pose.laser_on}
                    elif cmd == "center":
                        pose = actuator.apply(
                            TurretCommand(
                                pan_deg=float(servo_cfg["pan_center"]),
                                tilt_deg=float(servo_cfg["tilt_center"]),
                                laser_on=False,
                                reason="session_center",
                            )
                        )
                        resp = {"ok": True, "pan": pose.pan_deg, "tilt": pose.tilt_deg, "laser_on": pose.laser_on}
                    elif cmd == "laser":
                        armed = bool(req.get("armed", False))
                        on = bool(req.get("on", False))
                        actuator.set_armed(armed)
                        pose = actuator.apply(
                            TurretCommand(
                                pan_deg=actuator.current_pose.pan_deg,  # type: ignore[attr-defined]
                                tilt_deg=actuator.current_pose.tilt_deg,  # type: ignore[attr-defined]
                                laser_on=on,
                                reason="session_laser",
                            )
                        )
                        resp = {"ok": True, "pan": pose.pan_deg, "tilt": pose.tilt_deg, "laser_on": pose.laser_on}
                    elif cmd == "release":
                        actuator.release()
                        resp = {"ok": True, "released": True}
                    elif cmd == "status":
                        p = actuator.current_pose  # type: ignore[attr-defined]
                        resp = {"ok": True, "pan": p.pan_deg, "tilt": p.tilt_deg, "laser_on": p.laser_on}
                    elif cmd == "quit":
                        try:
                            stdout.write(json.dumps({"ok": True, "quit": True}) + "\n")
                            stdout.flush()
                        except BrokenPipeError:
                            pass
                        break
                    else:
                        resp = {"ok": False, "error": f"Unknown cmd: {cmd}"}
                except Exception as exc:
                    resp = {"ok": False, "error": str(exc)}
                try:
                    stdout.write(json.dumps(resp) + "\n")
                    stdout.flush()
                except BrokenPipeError:
                    break
    except _TerminationSignal:
        pass
    finally:
        actuator.emergency_stop()


def _handle_servo(args: argparse.Namespace, cfg: dict[str, Any]) -> int:
    sc = cfg["servo"]
    if args.servo_cmd in ("set", "move"):
        _validate_target_angles(args.pan, args.tilt, sc)
    if args.servo_cmd == "move" and (not math.isfinite(args.duration) or args.duration < 0):
        raise ValueError(f"Invalid move duration: {args.duration}")

    act = _build_actuator(cfg, mock=args.mock)
    act.initialize()
    try:
        with _termination_guard():
            if args.servo_cmd == "set":
                pose = act.apply(TurretCommand(args.pan, args.tilt, False, "cli_set"))
                if args.hold_s > 0:
                    time.sleep(args.hold_s)
                print(json.dumps({"pan": pose.pan_deg, "tilt": pose.tilt_deg}))
            elif args.servo_cmd == "center":
                pose = act.apply(TurretCommand(sc["pan_center"], sc["tilt_center"], False, "cli_center"))
                if args.hold_s > 0:
                    time.sleep(args.hold_s)
                print(json.dumps({"pan": pose.pan_deg, "tilt": pose.tilt_deg}))
            elif args.servo_cmd == "move":
                steps = max(1, int(args.duration / 0.02))
                p0 = float(sc["pan_center"])
                t0 = float(sc["tilt_center"])
                for i in range(1, steps + 1):
                    alpha = i / steps
                    act.apply(
                        TurretCommand(
                            p0 + (args.pan - p0) * alpha,
                            t0 + (args.tilt - t0) * alpha,
                            False,
                            "cli_move",
                        )
                    )
                    time.sleep(0.02)
                p = act.current_pose  # type: ignore[attr-defined]
                print(json.dumps({"pan": p.pan_deg, "tilt": p.tilt_deg}))
            elif args.servo_cmd == "sweep":
                for pan in (sc["pan_center"], sc["pan_min"], sc["pan_max"], sc["pan_center"]):
                    act.apply(TurretCommand(pan, sc["tilt_center"], False, "cli_sweep"))
                    time.sleep(0.4)
                print(json.dumps({"swept": True}))
            elif args.servo_cmd == "release":
                act.release()
                print(json.dumps({"released": True}))
            elif args.servo_cmd == "status":
                p = act.current_pose  # type: ignore[attr-defined]
                print(json.dumps({"pan": p.pan_deg, "tilt": p.tilt_deg, "laser_on": p.laser_on}))
    except _TerminationSignal:
        return 130
    finally:
        if not getattr(args, "keep_hold", False):
            act.emergency_stop()
    return 0


def _handle_track(args: argparse.Namespace, cfg: dict[str, Any]) -> int:
    from embed_tracker.preview.mjpeg import MjpegPreviewServer

    reg = build_default_registry()
    source, detector, estimator, controller, actuator = reg.build_pipeline(cfg)
    preview = MjpegPreviewServer(host="127.0.0.1", port=args.preview_port) if args.preview else None
    if preview is not None:
        preview.start()
    runner = PipelineRunner(
        source=source,
        detector=detector,
        estimator=estimator,
        controller=controller,
        actuator=actuator,
        control_hz=float(cfg["tracking"]["control_hz"]),
        metrics_path=args.metrics_out,
        armed=bool(args.armed),
        preview_callback=preview.update if preview is not None else None,
    )

    prev_int = signal.getsignal(signal.SIGINT)
    prev_term = signal.getsignal(signal.SIGTERM)

    def _sig_handler(signum: int, frame: Any) -> None:
        runner.request_stop()

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    try:
        records = runner.run(max_frames=args.max_frames, duration_s=args.duration)
    finally:
        signal.signal(signal.SIGINT, prev_int)
        signal.signal(signal.SIGTERM, prev_term)
        if preview is not None:
            preview.stop()
    print(json.dumps({"frames": len(records), "metrics_out": args.metrics_out}))
    return 0


def _handle_calibrate(args: argparse.Namespace, cfg: dict[str, Any]) -> int:
    from embed_tracker.controllers.homography import TurretCalibrator
    from embed_tracker.core.config import save_config

    pts = json.loads(Path(args.points_json).read_text(encoding="utf-8"))
    cal = TurretCalibrator(pts)
    if not cal.is_calibrated:
        raise ValueError("Calibration requires >= 4 non-collinear points")
    cfg["calibration"]["points"] = cal.points
    save_config(cfg, args.out_config)
    print(json.dumps({"calibrated": True, "points": len(cal.points), "out_config": args.out_config}))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="embed-tracker-pi")
    parser.add_argument("--config", default=None)
    parser.add_argument("--mock", action="store_true")
    sub = parser.add_subparsers(dest="command", required=True)

    servo_p = sub.add_parser("servo")
    servo_p.add_argument("--keep-hold", action="store_true")
    servo_sub = servo_p.add_subparsers(dest="servo_cmd", required=True)
    p_set = servo_sub.add_parser("set")
    p_set.add_argument("pan", type=float)
    p_set.add_argument("tilt", type=float)
    p_set.add_argument("--hold-s", type=float, default=0.35)
    p_move = servo_sub.add_parser("move")
    p_move.add_argument("pan", type=float)
    p_move.add_argument("tilt", type=float)
    p_move.add_argument("--duration", type=float, default=0.5)
    p_center = servo_sub.add_parser("center")
    p_center.add_argument("--hold-s", type=float, default=0.35)
    servo_sub.add_parser("sweep")
    servo_sub.add_parser("release")
    servo_sub.add_parser("status")

    sub.add_parser("session")

    track_p = sub.add_parser("track")
    track_p.add_argument("--armed", action="store_true")
    track_p.add_argument("--duration", type=float, default=None)
    track_p.add_argument("--max-frames", type=int, default=None)
    track_p.add_argument("--metrics-out", default="results/latest.jsonl")
    track_p.add_argument("--preview", action="store_true")
    track_p.add_argument("--preview-port", type=int, default=8088)

    cal_p = sub.add_parser("calibrate")
    cal_p.add_argument("--points-json", required=True, help="JSON list of {u, v, pan, tilt}")
    cal_p.add_argument("--out-config", default="configs/optimized.json")

    args = parser.parse_args(argv)
    cfg = load_config(args.config)
    if args.command == "servo":
        return _handle_servo(args, cfg)
    if args.command == "session":
        act = _build_actuator(cfg, mock=args.mock)
        act.initialize()
        run_session_stream(sys.stdin, sys.stdout, act, cfg["servo"])
        return 0
    if args.command == "track":
        return _handle_track(args, cfg)
    if args.command == "calibrate":
        return _handle_calibrate(args, cfg)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
