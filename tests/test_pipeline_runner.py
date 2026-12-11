import json
import pytest
from embed_tracker.core.config import load_config
from embed_tracker.core.registry import build_default_registry
from embed_tracker.core.runner import PipelineRunner


def test_pipeline_runner_executes_and_guarantees_cleanup_on_completion(tmp_path):
    cfg = load_config()
    cfg["pipeline"]["source"] = {"type": "synthetic", "params": {"width": 320, "height": 240, "max_frames": 5}}
    cfg["pipeline"]["actuator"] = {"type": "mock", "params": {}}
    reg = build_default_registry()
    source, detector, estimator, controller, actuator = reg.build_pipeline(cfg)

    metrics_file = tmp_path / "run.jsonl"
    runner = PipelineRunner(
        source=source,
        detector=detector,
        estimator=estimator,
        controller=controller,
        actuator=actuator,
        control_hz=120.0,
        metrics_path=metrics_file,
        armed=True,
    )
    records = runner.run()
    assert len(records) == 5
    assert actuator.released is True
    assert actuator.current_pose.laser_on is False
    lines = [json.loads(line) for line in metrics_file.read_text().splitlines()]
    assert len(lines) == 5
    assert lines[0]["e2e_ms"] >= 0.0


def test_pipeline_runner_forces_emergency_stop_when_detector_raises():
    cfg = load_config()
    cfg["pipeline"]["source"] = {"type": "synthetic", "params": {"width": 160, "height": 120, "max_frames": 3}}
    cfg["pipeline"]["actuator"] = {"type": "mock", "params": {}}
    reg = build_default_registry()
    source, _detector, estimator, controller, actuator = reg.build_pipeline(cfg)

    class BoomDetector:
        def detect(self, frame, roi_hint=None):
            raise RuntimeError("boom")

    runner = PipelineRunner(source, BoomDetector(), estimator, controller, actuator, armed=True)
    with pytest.raises(RuntimeError, match="boom"):
        runner.run()

    assert actuator.released is True
    assert actuator.armed is False
    assert actuator.current_pose.laser_on is False
