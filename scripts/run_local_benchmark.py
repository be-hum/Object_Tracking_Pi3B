"""Reproducible local M1 (baseline) vs M3 (optimized) synthetic benchmark."""

from pathlib import Path
from embed_tracker.bench.report import compare_runs
from embed_tracker.core.config import load_config
from embed_tracker.core.registry import build_default_registry
from embed_tracker.core.runner import PipelineRunner


def run_profile(cfg_path: str, out_path: str) -> None:
    cfg = load_config(cfg_path)
    cfg["pipeline"]["source"] = {
        "type": "synthetic",
        "params": {
            "width": 640,
            "height": 480,
            "max_frames": 90,
            "trajectory": "circle",
            "noise_std": 3.0,
        },
    }
    cfg["pipeline"]["actuator"] = {"type": "mock", "params": {}}
    reg = build_default_registry()
    source, detector, estimator, controller, actuator = reg.build_pipeline(cfg)
    runner = PipelineRunner(
        source=source,
        detector=detector,
        estimator=estimator,
        controller=controller,
        actuator=actuator,
        control_hz=120.0,
        metrics_path=out_path,
        armed=True,
    )
    runner.run()


if __name__ == "__main__":
    Path("results").mkdir(exist_ok=True)
    run_profile("configs/baseline.json", "results/bench_m1.jsonl")
    run_profile("configs/optimized.json", "results/bench_m3.jsonl")
    print(compare_runs("results/bench_m1.jsonl", "results/bench_m3.jsonl"))
