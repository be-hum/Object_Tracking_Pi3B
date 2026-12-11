"""Local PC -> lan-pi SSH deployment, command runner, and persistent JSON-line servo session."""

import json
import math
import shlex
import subprocess
from pathlib import Path
from typing import Any, Callable


class RemotePiClient:
    def __init__(
        self,
        host: str = "lan-pi",
        remote_dir: str = "~/embed-tracker",
        runner: Callable[..., Any] = subprocess.run,
    ):
        self.host = host
        self.remote_dir = remote_dir
        self._runner = runner

    def _validate_angle(self, val: Any, name: str) -> float:
        if isinstance(val, bool) or not isinstance(val, (int, float)):
            raise ValueError(f"Expected numeric {name}: {val!r}")
        f = float(val)
        if not math.isfinite(f):
            raise ValueError(f"Non-finite {name}: {val}")
        return f

    def deploy(self, local_dir: str | Path = ".") -> None:
        src = str(Path(local_dir).resolve()) + "/"
        cmd = [
            "rsync",
            "-avz",
            "--delete",
            "--exclude", ".git",
            "--exclude", ".venv",
            "--exclude", "__pycache__",
            "--exclude", "results",
            src,
            f"{self.host}:{self.remote_dir}/",
        ]
        res = self._runner(cmd, check=True)
        if getattr(res, "returncode", 0) != 0:
            raise RuntimeError("rsync deploy failed")

    def run_pi_cli(self, pi_args: str, allocate_tty: bool = False) -> str:
        remote_cmd = (
            f"cd {self.remote_dir} && PYTHONPATH=src /usr/bin/python3 -m embed_tracker.cli.pi_cli {pi_args}"
        )
        ssh_cmd = ["ssh", "-tt", self.host, remote_cmd] if allocate_tty else ["ssh", self.host, remote_cmd]
        res = self._runner(ssh_cmd, check=True, text=True, capture_output=True)
        return res.stdout

    def fetch_file(self, remote_rel_path: str, local_path: str | Path) -> Path:
        dst = Path(local_path)
        dst.parent.mkdir(parents=True, exist_ok=True)
        self._runner(["scp", f"{self.host}:{self.remote_dir}/{remote_rel_path}", str(dst)], check=True)
        return dst

    def servo_set(self, pan: float, tilt: float) -> str:
        p = self._validate_angle(pan, "pan")
        t = self._validate_angle(tilt, "tilt")
        return self.run_pi_cli(f"servo set {p} {t}")

    def servo_move(self, pan: float, tilt: float, duration: float = 0.5) -> str:
        p = self._validate_angle(pan, "pan")
        t = self._validate_angle(tilt, "tilt")
        d = self._validate_angle(duration, "duration")
        if d < 0:
            raise ValueError(f"duration must be >= 0: {d}")
        return self.run_pi_cli(f"servo move {p} {t} --duration {d}")

    def servo_center(self) -> str:
        return self.run_pi_cli("servo center")

    def servo_sweep(self) -> str:
        return self.run_pi_cli("servo sweep")

    def servo_release(self) -> str:
        return self.run_pi_cli("servo release")

    def servo_status(self) -> str:
        return self.run_pi_cli("servo status")

    def calibrate(self, points_json_local: str | Path, out_config_rel: str = "configs/optimized.json") -> str:
        remote_pts = "results/calib_points.json"
        self._runner(
            ["scp", str(Path(points_json_local)), f"{self.host}:{self.remote_dir}/{remote_pts}"],
            check=True,
        )
        return self.run_pi_cli(
            f"calibrate --points-json {shlex.quote(remote_pts)} --out-config {shlex.quote(out_config_rel)}"
        )

    def track(
        self,
        config_rel: str = "configs/baseline.json",
        armed: bool = False,
        duration_s: float | None = None,
        metrics_rel: str = "results/latest.jsonl",
        local_metrics_out: str | Path | None = None,
        preview: bool = False,
        preview_port: int = 8088,
    ) -> str:
        parts = [
            f"--config {shlex.quote(config_rel)}",
            "track",
            f"--metrics-out {shlex.quote(metrics_rel)}",
        ]
        if armed:
            parts.append("--armed")
        if duration_s is not None:
            parts.append(f"--duration {float(duration_s)}")
        if preview:
            parts.append(f"--preview --preview-port {int(preview_port)}")
        try:
            out = self.run_pi_cli(" ".join(parts), allocate_tty=(duration_s is None))
        except KeyboardInterrupt:
            try:
                self.servo_release()
            except Exception:
                pass
            raise
        if local_metrics_out is not None:
            self.fetch_file(metrics_rel, local_metrics_out)
        return out

    def preview_tunnel_cmd(self, port: int = 8088) -> list[str]:
        p = int(port)
        return ["ssh", "-N", "-L", f"{p}:127.0.0.1:{p}", self.host]


class RemoteServoSession:
    """Persistent single-SSH-channel JSON-line client for low-latency servo control."""

    def __init__(self, host: str = "lan-pi", remote_dir: str = "~/embed-tracker"):
        self.host = host
        self.remote_dir = remote_dir
        self._proc: subprocess.Popen[str] | None = None

    def __enter__(self) -> "RemoteServoSession":
        self.open()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def open(self) -> None:
        remote_cmd = f"cd {self.remote_dir} && PYTHONPATH=src /usr/bin/python3 -m embed_tracker.cli.pi_cli session"
        self._proc = subprocess.Popen(
            ["ssh", "-T", self.host, remote_cmd],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

    def send(self, payload: dict[str, Any]) -> dict[str, Any]:
        if self._proc is None or self._proc.stdin is None or self._proc.stdout is None:
            raise RuntimeError("RemoteServoSession is not open")
        self._proc.stdin.write(json.dumps(payload, allow_nan=False) + "\n")
        self._proc.stdin.flush()
        line = self._proc.stdout.readline()
        if not line:
            raise EOFError("Remote SSH session closed unexpectedly")
        return json.loads(line)

    def set_angles(self, pan: float, tilt: float) -> dict[str, Any]:
        if isinstance(pan, bool) or isinstance(tilt, bool):
            raise ValueError("Angles must be numeric, not bool")
        fpan = float(pan)
        ftilt = float(tilt)
        if not (math.isfinite(fpan) and math.isfinite(ftilt)):
            raise ValueError(f"Non-finite angles: pan={pan}, tilt={tilt}")
        return self.send({"cmd": "set", "pan": fpan, "tilt": ftilt})

    def center(self) -> dict[str, Any]:
        return self.send({"cmd": "center"})

    def set_laser(self, armed: bool, on: bool) -> dict[str, Any]:
        return self.send({"cmd": "laser", "armed": bool(armed), "on": bool(on)})

    def close(self) -> None:
        if self._proc is not None:
            try:
                if self._proc.stdin and not self._proc.stdin.closed:
                    self._proc.stdin.write(json.dumps({"cmd": "quit"}) + "\n")
                    self._proc.stdin.flush()
                    self._proc.stdin.close()
            except Exception:
                pass
            try:
                self._proc.wait(timeout=3.0)
            except Exception:
                self._proc.terminate()
            self._proc = None
