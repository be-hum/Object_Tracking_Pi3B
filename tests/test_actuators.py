import math
import pytest

from embed_tracker.actuators.mock import MockActuator
from embed_tracker.actuators.pca9685_laser import PCA9685LaserActuator
from embed_tracker.core.config import DEFAULT_CONFIG
from embed_tracker.core.types import TurretCommand


class FakeSMBus:
    def __init__(self):
        self.regs = {0x00: 0x10}
        self.writes = []

    def read_byte_data(self, addr, reg):
        return self.regs.get(reg, 0)

    def write_byte_data(self, addr, reg, val):
        self.regs[reg] = val & 0xFF
        self.writes.append((addr, reg, val & 0xFF))

    def write_i2c_block_data(self, addr, reg, data):
        self.writes.append((addr, reg, list(data)))

    def close(self):
        self.writes.append(("close",))


class FakeLgpio:
    def __init__(self):
        self.writes = []
        self.freed = []

    def gpiochip_open(self, idx):
        return 42

    def gpio_claim_output(self, h, pin, level):
        self.writes.append((pin, level))

    def gpio_write(self, h, pin, level):
        self.writes.append((pin, level))

    def gpio_free(self, h, pin):
        self.freed.append((h, pin))

    def gpiochip_close(self, h):
        self.freed.append(("close", h))


def test_mock_actuator_clamps_and_enforces_laser_interlock():
    act = MockActuator(DEFAULT_CONFIG["servo"])
    act.initialize()
    pose = act.apply(TurretCommand(pan_deg=200.0, tilt_deg=-10.0, laser_on=True, reason="test"))
    assert pose.pan_deg == 120.0
    assert pose.tilt_deg == 60.0
    assert pose.laser_on is False  # disarmed by default

    act.set_armed(True)
    pose2 = act.apply(TurretCommand(pan_deg=90.0, tilt_deg=90.0, laser_on=True, reason="armed"))
    assert pose2.laser_on is True

    act.emergency_stop()
    assert act.released is True
    assert act.current_pose.laser_on is False


def test_pca9685_actuator_rejects_nan_and_cleans_up_on_emergency_stop():
    bus = FakeSMBus()
    gpio = FakeLgpio()
    act = PCA9685LaserActuator(
        DEFAULT_CONFIG["servo"],
        DEFAULT_CONFIG["laser"],
        bus_factory=lambda _: bus,
        gpio_backend=gpio,
    )
    act.initialize()
    with pytest.raises(ValueError):
        act.apply(TurretCommand(pan_deg=math.nan, tilt_deg=90.0, laser_on=False, reason="bad"))

    act.set_armed(True)
    pose = act.apply(TurretCommand(pan_deg=90.0, tilt_deg=90.0, laser_on=True, reason="ok"))
    assert pose.laser_on is True
    act.emergency_stop()
    assert gpio.writes[-1] == (12, 0)
    assert ("close", 42) in gpio.freed
