"""Plugin registry assembling 5-stage tracking pipelines from config."""

from typing import Any, Callable
from embed_tracker.actuators.mock import MockActuator
from embed_tracker.actuators.pca9685_laser import PCA9685LaserActuator
from embed_tracker.controllers.direct import DirectHomographyController
from embed_tracker.controllers.homography import TurretCalibrator
from embed_tracker.controllers.profiled import ProfiledHomographyController
from embed_tracker.detectors.color_blob import ColorBlobDetector
from embed_tracker.detectors.tennis_ball import TennisBallDetector
from embed_tracker.estimators.ema import EmaEstimator
from embed_tracker.estimators.kalman import KalmanEstimator
from embed_tracker.estimators.passthrough import PassThroughEstimator
from embed_tracker.sources.picamera2_src import PiCamera2Source
from embed_tracker.sources.synthetic import SyntheticSource
from embed_tracker.sources.video_file import VideoFileSource


class ComponentRegistry:
    def __init__(self):
        self._sources: dict[str, Callable[..., Any]] = {}
        self._detectors: dict[str, Callable[..., Any]] = {}
        self._estimators: dict[str, Callable[..., Any]] = {}
        self._controllers: dict[str, Callable[..., Any]] = {}
        self._actuators: dict[str, Callable[..., Any]] = {}

    def register_source(self, name: str, factory: Callable[..., Any]) -> None:
        self._sources[name] = factory

    def register_detector(self, name: str, factory: Callable[..., Any]) -> None:
        self._detectors[name] = factory

    def register_estimator(self, name: str, factory: Callable[..., Any]) -> None:
        self._estimators[name] = factory

    def register_controller(self, name: str, factory: Callable[..., Any]) -> None:
        self._controllers[name] = factory

    def register_actuator(self, name: str, factory: Callable[..., Any]) -> None:
        self._actuators[name] = factory

    def _get(self, table: dict[str, Callable[..., Any]], kind: str, name: str) -> Callable[..., Any]:
        if name not in table:
            raise KeyError(f"Unknown {kind} plugin '{name}'. Registered: {sorted(table)}")
        return table[name]

    def build_pipeline(self, cfg: dict[str, Any]) -> tuple[Any, Any, Any, Any, Any]:
        pipe = cfg["pipeline"]
        src_spec = pipe["source"]
        det_spec = pipe["detector"]
        est_spec = pipe["estimator"]
        ctl_spec = pipe["controller"]
        act_spec = pipe["actuator"]

        calibrator = TurretCalibrator(cfg.get("calibration", {}).get("points", []))
        lost_timeout = float(cfg["tracking"]["lost_timeout_s"])

        source = self._get(self._sources, "source", src_spec["type"])(**src_spec.get("params", {}))
        detector = self._get(self._detectors, "detector", det_spec["type"])(**det_spec.get("params", {}))
        estimator = self._get(self._estimators, "estimator", est_spec["type"])(**est_spec.get("params", {}))
        controller = self._get(self._controllers, "controller", ctl_spec["type"])(
            servo_cfg=cfg["servo"],
            calibrator=calibrator,
            lost_timeout_s=lost_timeout,
            **ctl_spec.get("params", {}),
        )
        actuator = self._get(self._actuators, "actuator", act_spec["type"])(
            cfg=cfg,
            **act_spec.get("params", {}),
        )
        return source, detector, estimator, controller, actuator


def build_default_registry() -> ComponentRegistry:
    reg = ComponentRegistry()
    reg.register_source("synthetic", SyntheticSource)
    reg.register_source("video_file", VideoFileSource)
    reg.register_source("picamera2", PiCamera2Source)

    reg.register_detector("tennis_ball", TennisBallDetector)
    reg.register_detector("color_blob", ColorBlobDetector)
    reg.register_estimator("passthrough", PassThroughEstimator)
    reg.register_estimator("ema", EmaEstimator)
    reg.register_estimator("kalman", KalmanEstimator)
    reg.register_controller("direct_homography", DirectHomographyController)
    reg.register_controller("profiled_homography", ProfiledHomographyController)

    reg.register_actuator("mock", lambda cfg, **kw: MockActuator(cfg["servo"]))
    reg.register_actuator(
        "pca9685_laser",
        lambda cfg, **kw: PCA9685LaserActuator(cfg["servo"], cfg["laser"]),
    )
    return reg
