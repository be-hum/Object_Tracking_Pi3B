"""PCA9685 I2C 16-channel PWM servo + lgpio 3-pin laser actuator."""

import time
from typing import Any
from embed_tracker.actuators.mock import clamp_angle
from embed_tracker.core.interfaces import TurretActuator
from embed_tracker.core.types import TurretCommand, TurretPose

_MODE1 = 0x00
_MODE2 = 0x01
_LED0_ON_L = 0x06
_ALL_LED_ON_L = 0xFA
_PRESCALE = 0xFE

_MODE1_RESTART = 0x80
_MODE1_AI = 0x20
_MODE1_SLEEP = 0x10
_MODE2_OUTDRV = 0x04
_OSC_HZ = 25_000_000


class PCA9685LaserActuator(TurretActuator):
    def __init__(
        self,
        servo_cfg: dict[str, Any],
        laser_cfg: dict[str, Any],
        bus_factory: Any = None,
        gpio_backend: Any = None,
    ):
        self.servo_cfg = dict(servo_cfg)
        self.laser_cfg = dict(laser_cfg)
        self._bus_factory = bus_factory
        self._gpio = gpio_backend
        self._bus: Any = None
        self._gpio_handle: Any = None
        self._armed = False
        self.current_pose = TurretPose(
            pan_deg=float(servo_cfg["pan_center"]),
            tilt_deg=float(servo_cfg["tilt_center"]),
            laser_on=False,
        )

    def initialize(self) -> None:
        if self._bus_factory is None:
            from smbus2 import SMBus  # type: ignore
            self._bus_factory = SMBus
        if self._gpio is None:
            import lgpio  # type: ignore
            self._gpio = lgpio

        addr = int(self.servo_cfg["address"])
        bus_num = int(self.servo_cfg["bus"])
        freq_hz = int(self.servo_cfg["freq_hz"])
        pin = int(self.laser_cfg["gpio_pin"])
        off_level = 0 if bool(self.laser_cfg["active_high"]) else 1

        try:
            self._bus = self._bus_factory(bus_num)
            self._init_pca9685(addr, freq_hz)
            self._gpio_handle = self._gpio.gpiochip_open(0)
            self._gpio.gpio_claim_output(self._gpio_handle, pin, off_level)
            self._armed = False
            self._write_laser(False)
        except Exception:
            self.emergency_stop()
            raise

    def _init_pca9685(self, addr: int, freq_hz: int) -> None:
        self._bus.write_byte_data(addr, _MODE2, _MODE2_OUTDRV)
        self._bus.write_byte_data(addr, _MODE1, _MODE1_AI)
        time.sleep(0.005)
        old_mode = self._bus.read_byte_data(addr, _MODE1)
        prescale = round(_OSC_HZ / (4096.0 * freq_hz)) - 1
        self._bus.write_byte_data(addr, _MODE1, (old_mode & 0x7F) | _MODE1_SLEEP)
        self._bus.write_byte_data(addr, _PRESCALE, prescale & 0xFF)
        self._bus.write_byte_data(addr, _MODE1, old_mode & ~_MODE1_SLEEP)
        time.sleep(0.005)
        self._bus.write_byte_data(addr, _MODE1, old_mode | _MODE1_RESTART | _MODE1_AI)

    def _angle_to_off_tick(self, angle_deg: float) -> int:
        min_us = float(self.servo_cfg["min_us"])
        max_us = float(self.servo_cfg["max_us"])
        freq_hz = float(self.servo_cfg["freq_hz"])
        pulse_us = min_us + (max(0.0, min(180.0, angle_deg)) / 180.0) * (max_us - min_us)
        period_us = 1_000_000.0 / freq_hz
        tick = int(round((pulse_us / period_us) * 4096.0))
        return max(0, min(4095, tick))

    def _write_servo(self, channel: int, angle_deg: float) -> None:
        if self._bus is None:
            raise RuntimeError("PCA9685 bus is not initialized")
        addr = int(self.servo_cfg["address"])
        off_tick = self._angle_to_off_tick(angle_deg)
        reg = _LED0_ON_L + 4 * int(channel)
        self._bus.write_i2c_block_data(addr, reg, [0, 0, off_tick & 0xFF, (off_tick >> 8) & 0x0F])

    def _write_laser(self, on: bool) -> None:
        if self._gpio is None or self._gpio_handle is None:
            return
        pin = int(self.laser_cfg["gpio_pin"])
        active_high = bool(self.laser_cfg["active_high"])
        level = (1 if on else 0) if active_high else (0 if on else 1)
        self._gpio.gpio_write(self._gpio_handle, pin, level)

    def set_armed(self, armed: bool) -> None:
        self._armed = bool(armed)
        if not self._armed:
            self._write_laser(False)
            self.current_pose = TurretPose(self.current_pose.pan_deg, self.current_pose.tilt_deg, False)

    def apply(self, cmd: TurretCommand) -> TurretPose:
        pan = clamp_angle(cmd.pan_deg, self.servo_cfg["pan_min"], self.servo_cfg["pan_max"])
        tilt = clamp_angle(cmd.tilt_deg, self.servo_cfg["tilt_min"], self.servo_cfg["tilt_max"])
        self._write_servo(int(self.servo_cfg["pan_channel"]), pan)
        self._write_servo(int(self.servo_cfg["tilt_channel"]), tilt)
        laser_on = bool(cmd.laser_on) and self._armed
        self._write_laser(laser_on)
        self.current_pose = TurretPose(pan_deg=pan, tilt_deg=tilt, laser_on=laser_on)
        return self.current_pose

    def release(self) -> None:
        try:
            self._write_laser(False)
        finally:
            if self._bus is not None:
                try:
                    addr = int(self.servo_cfg["address"])
                    self._bus.write_i2c_block_data(addr, _ALL_LED_ON_L, [0, 0, 0, 0x10])
                except Exception:
                    pass
        self.current_pose = TurretPose(self.current_pose.pan_deg, self.current_pose.tilt_deg, False)

    def emergency_stop(self) -> None:
        self._armed = False
        try:
            self.release()
        finally:
            if self._gpio is not None and self._gpio_handle is not None:
                try:
                    self._gpio.gpio_free(self._gpio_handle, int(self.laser_cfg["gpio_pin"]))
                except Exception:
                    pass
                try:
                    self._gpio.gpiochip_close(self._gpio_handle)
                except Exception:
                    pass
                self._gpio_handle = None
            if self._bus is not None:
                try:
                    self._bus.close()
                except Exception:
                    pass
                self._bus = None
