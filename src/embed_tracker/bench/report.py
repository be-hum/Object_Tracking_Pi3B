"""Summarize and compare JSONL benchmark runs."""

import json
import math
import statistics
from pathlib import Path


def _percentile(sorted_vals: list[float], pct: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = min(len(sorted_vals) - 1, max(0, int(math.ceil((pct / 100.0) * len(sorted_vals)) - 1)))
    return sorted_vals[idx]


def summarize_run(jsonl_path: str | Path) -> dict[str, float]:
    rows = [json.loads(line) for line in Path(jsonl_path).read_text(encoding="utf-8").splitlines() if line.strip()]
    if not rows:
        raise ValueError(f"Empty metrics file: {jsonl_path}")

    e2e = sorted(float(r["e2e_ms"]) for r in rows)
    det = sorted(float(r["detect_ms"]) for r in rows)
    rss = [float(r["rss_mb"]) for r in rows]
    deltas = [float(r["servo_delta_deg"]) for r in rows]
    mean_e2e = statistics.fmean(e2e)
    return {
        "frames": float(len(rows)),
        "fps_est": 1000.0 / mean_e2e if mean_e2e > 0 else 0.0,
        "e2e_p50_ms": _percentile(e2e, 50.0),
        "e2e_p95_ms": _percentile(e2e, 95.0),
        "detect_p50_ms": _percentile(det, 50.0),
        "rss_max_mb": max(rss),
        "jitter_deg_std": statistics.pstdev(deltas) if len(deltas) > 1 else 0.0,
    }


def compare_runs(path_a: str | Path, path_b: str | Path) -> str:
    a = summarize_run(path_a)
    b = summarize_run(path_b)
    lines = [
        f"{'metric':<16} | {'run_a':>10} | {'run_b':>10} | {'delta':>10}",
        "-" * 55,
    ]
    for k in ("frames", "fps_est", "e2e_p50_ms", "e2e_p95_ms", "detect_p50_ms", "rss_max_mb", "jitter_deg_std"):
        va, vb = a[k], b[k]
        lines.append(f"{k:<16} | {va:>10.2f} | {vb:>10.2f} | {vb - va:>+10.2f}")
    return "\n".join(lines)
