import json
import math
from types import SimpleNamespace
import pytest
from embed_tracker.bench.report import compare_runs, summarize_run
from embed_tracker.ssh_remote.client import RemotePiClient


def test_bench_summarize_and_compare_runs(tmp_path):
    run_a = tmp_path / "m1.jsonl"
    run_b = tmp_path / "m3.jsonl"
    run_a.write_text("\n".join([
        json.dumps({"e2e_ms": 40.0, "detect_ms": 22.0, "rss_mb": 120.0, "servo_delta_deg": 2.5}),
        json.dumps({"e2e_ms": 50.0, "detect_ms": 24.0, "rss_mb": 122.0, "servo_delta_deg": 0.2}),
    ]) + "\n")
    run_b.write_text("\n".join([
        json.dumps({"e2e_ms": 15.0, "detect_ms": 6.0, "rss_mb": 95.0, "servo_delta_deg": 0.4}),
        json.dumps({"e2e_ms": 18.0, "detect_ms": 7.0, "rss_mb": 95.5, "servo_delta_deg": 0.3}),
    ]) + "\n")

    sa = summarize_run(run_a)
    assert sa["frames"] == 2
    assert sa["rss_max_mb"] == 122.0
    table = compare_runs(run_a, run_b)
    assert "e2e_p50_ms" in table and "rss_max_mb" in table


def test_remote_pi_client_builds_rsync_and_ssh_commands_and_rejects_nan():
    calls = []

    def fake_run(cmd, **kwargs):
        calls.append(cmd)
        return SimpleNamespace(returncode=0, stdout='{"ok":true}', stderr="")

    client = RemotePiClient(host="lan-pi", remote_dir="~/embed-tracker", runner=fake_run)
    with pytest.raises(ValueError):
        client.servo_set(math.nan, 90.0)
    assert len(calls) == 0

    client.deploy(local_dir="/tmp/proj")
    client.servo_set(92.0, 88.0)

    assert calls[0][0] == "rsync"
    assert "lan-pi:~/embed-tracker/" in calls[0][-1]
    assert calls[1][:2] == ["ssh", "lan-pi"]
    assert "servo set 92.0 88.0" in calls[1][-1]
