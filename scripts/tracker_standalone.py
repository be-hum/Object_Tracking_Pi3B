#!/usr/bin/env python3
"""고정 Pi Camera V2 + PCA9685(SG90/SG90S) + 3핀 레이저 테니스공 추적 단일 통합 서버."""

import atexit
import copy
import json
import math
import os
import signal
import threading
import time
from pathlib import Path

import cv2
import lgpio
import numpy as np
from flask import Flask, Response, jsonify, render_template_string, request
from picamera2 import Picamera2
from smbus2 import SMBus


# =============================================================================
# 1. 설정 로드/저장 (config_store)
# =============================================================================

CONFIG_PATH = Path(__file__).resolve().parent / "config.json"

DEFAULT_CONFIG = {
    "servo": {
        "bus": 1,
        "address": 0x40,
        "freq_hz": 50,
        "pan_channel": 1,
        "tilt_channel": 2,
        "pan_min": 50.0,
        "pan_max": 130.0,
        "tilt_min": 90.0,
        "tilt_max": 130.0,
        "pan_center": 90.0,
        "tilt_center": 90.0,
        "pan_backlash_deg": 0.0,
        "tilt_backlash_deg": 0.0,
        "deadband_deg": 0.4,
        "max_step_deg": 12.0,
        "min_us": 500,
        "max_us": 2400,
    },
    "laser": {
        "gpio_pin": 12,
        "active_high": True,
    },
    "camera": {
        "main_size": [640, 480],
        "lores_size": [640, 480],
        "fps": 40,
        "hflip": True,
        "vflip": True,
    },
    "hsv_ball": {
        "h_min": 22,
        "h_max": 58,
        "s_min": 95,
        "s_max": 255,
        "v_min": 70,
        "v_max": 255,
        "min_radius": 8,
        "max_radius": 140,
        "min_circularity": 0.50,
        "ema_alpha": 0.72,
    },
    "tracking": {
        "control_hz": 40,
        "lost_timeout_s": 0.5,
        "lock_stable_s": 0.08,
        "lock_tol_deg": 3.0,
        "lead_time_s": 0.045,
        "calib_margin_ratio": 0.12,
    },
    "calibration": {
        "points": [],
    },
}


def _deep_merge(base, override):
    result = copy.deepcopy(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(result.get(k), dict):
            result[k] = _deep_merge(result[k], v)
        else:
            result[k] = v
    return result


def load_config(path=CONFIG_PATH):
    """config.json을 로드하고 누락된 필드는 기본값으로 채웁니다."""
    p = Path(path)
    if not p.exists():
        cfg = copy.deepcopy(DEFAULT_CONFIG)
        save_config(cfg, p)
        return cfg
    with p.open("r", encoding="utf-8") as f:
        data = json.load(f)
    return _deep_merge(DEFAULT_CONFIG, data)


def save_config(cfg, path=CONFIG_PATH):
    """설정을 config.json에 원자적으로 저장합니다."""
    p = Path(path)
    tmp = p.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2, ensure_ascii=False)
    tmp.replace(p)


# =============================================================================
# 2. PCA9685 I2C 서보 드라이버 (pca9685_servo)
# =============================================================================

MODE1 = 0x00
MODE2 = 0x01
LED0_ON_L = 0x06
ALL_LED_ON_L = 0xFA
PRESCALE = 0xFE

MODE1_RESTART = 0x80
MODE1_AI = 0x20
MODE1_SLEEP = 0x10
MODE1_ALLCALL = 0x01
MODE2_OUTDRV = 0x04

OSC_CLOCK_HZ = 25_000_000
DEFAULT_BUS = 1
DEFAULT_ADDR = 0x40
DEFAULT_FREQ_HZ = 50
DEFAULT_MIN_US = 500
DEFAULT_MAX_US = 2400


class PCA9685Servo:
    """I2C(SDA/SCL)로 연결된 PCA9685 16채널 PWM 서보 드라이버."""

    def __init__(self, bus_num=DEFAULT_BUS, address=DEFAULT_ADDR, freq_hz=DEFAULT_FREQ_HZ, init_chip=True):
        self.bus_num = bus_num
        self.address = address
        self.freq_hz = freq_hz
        self.period_us = 1_000_000.0 / freq_hz
        self._bus = SMBus(bus_num)
        self._angles = {}
        if init_chip:
            self.set_pwm_freq(freq_hz)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    def close(self):
        """I2C 버스 핸들을 닫습니다."""
        if self._bus is not None:
            self._bus.close()
            self._bus = None

    @staticmethod
    def _validate_channel(channel):
        if not 0 <= channel <= 15:
            raise ValueError(f"채널은 0~15 범위여야 합니다: {channel}")

    def read_reg(self, reg):
        return self._bus.read_byte_data(self.address, reg)

    def write_reg(self, reg, val):
        self._bus.write_byte_data(self.address, reg, val & 0xFF)

    def set_pwm_freq(self, freq_hz):
        """PWM 출력 주파수를 설정합니다 (서보모터 표준: 50Hz)."""
        prescale = round(OSC_CLOCK_HZ / (4096.0 * freq_hz)) - 1
        prescale = max(3, min(255, prescale))

        old_mode = self.read_reg(MODE1)
        cur_prescale = self.read_reg(PRESCALE)
        cur_mode2 = self.read_reg(MODE2)

        if cur_prescale == prescale and not (old_mode & MODE1_SLEEP) and (old_mode & MODE1_AI) and cur_mode2 == MODE2_OUTDRV:
            self.freq_hz = OSC_CLOCK_HZ / (4096.0 * (prescale + 1))
            self.period_us = 1_000_000.0 / self.freq_hz
            return

        sleep_mode = (old_mode & ~MODE1_RESTART) | MODE1_SLEEP
        self.write_reg(MODE1, sleep_mode)
        self.write_reg(PRESCALE, prescale)
        self.write_reg(MODE2, MODE2_OUTDRV)

        wake_mode = (old_mode & ~MODE1_SLEEP) | MODE1_AI | MODE1_ALLCALL
        self.write_reg(MODE1, wake_mode)
        time.sleep(0.005)
        if self.read_reg(MODE1) & MODE1_RESTART:
            self.write_reg(MODE1, wake_mode | MODE1_RESTART)

        self.freq_hz = OSC_CLOCK_HZ / (4096.0 * (prescale + 1))
        self.period_us = 1_000_000.0 / self.freq_hz

    def set_pwm(self, channel, on, off):
        """지정 채널의 12비트 ON/OFF 카운트(0~4095)를 설정합니다."""
        self._validate_channel(channel)
        reg = LED0_ON_L + 4 * channel
        self._bus.write_i2c_block_data(
            self.address,
            reg,
            [on & 0xFF, (on >> 8) & 0x1F, off & 0xFF, (off >> 8) & 0x1F],
        )

    def set_pulse_us(self, channel, pulse_us):
        """지정 채널에 펄스 폭(마이크로초)을 출력합니다. 0 이하면 출력 끔."""
        self._validate_channel(channel)
        if pulse_us <= 0:
            self.release(channel)
            return
        off = round(pulse_us * 4096.0 / self.period_us)
        off = max(1, min(4095, off))
        self.set_pwm(channel, 0, off)

    def set_angle(self, channel, angle, min_us=DEFAULT_MIN_US, max_us=DEFAULT_MAX_US):
        """지정 채널 서보를 각도(0~180도)로 이동시킵니다."""
        self._validate_channel(channel)
        clamped = max(0.0, min(180.0, float(angle)))
        pulse_us = min_us + (max_us - min_us) * (clamped / 180.0)
        self.set_pulse_us(channel, pulse_us)
        self._angles[channel] = clamped
        return clamped

    def release(self, channel=None):
        """PWM 출력을 끕니다. channel=None이면 전체(0~15) 채널을 끕니다."""
        if self._bus is None:
            return
        if channel is None:
            self._bus.write_i2c_block_data(self.address, ALL_LED_ON_L, [0x00, 0x00, 0x00, 0x10])
            return
        self._validate_channel(channel)
        reg = LED0_ON_L + 4 * channel
        self._bus.write_i2c_block_data(self.address, reg, [0x00, 0x00, 0x00, 0x10])


# =============================================================================
# 3. 3핀 레이저 GPIO 안전 제어기 (laser)
# =============================================================================

class LaserController:
    """ARM(무장) 인터록을 포함한 3핀 레이저 ON/OFF 제어기."""

    def __init__(self, gpio_pin=12, active_high=True, chip_index=0):
        self.gpio_pin = int(gpio_pin)
        self.active_high = bool(active_high)
        self.armed = False
        self.is_on = False
        self._handle = lgpio.gpiochip_open(chip_index)
        off_level = 0 if self.active_high else 1
        lgpio.gpio_claim_output(self._handle, self.gpio_pin, off_level)

    def _write_hw(self, on):
        if self._handle is None:
            return
        level = (1 if on else 0) if self.active_high else (0 if on else 1)
        lgpio.gpio_write(self._handle, self.gpio_pin, level)
        self.is_on = bool(on)

    def set_armed(self, armed):
        """무장 상태를 변경합니다. 해제 시 즉시 레이저를 끕니다."""
        self.armed = bool(armed)
        if not self.armed:
            self._write_hw(False)

    def set_on(self, on, force_unarmed=False):
        """레이저 출력을 제어합니다. 기본적으로 armed=True일 때만 켜집니다."""
        if on and not self.armed and not force_unarmed:
            self._write_hw(False)
            return False
        self._write_hw(bool(on))
        return self.is_on

    def force_off(self):
        """무장 상태와 무관하게 레이저를 즉시 끕니다."""
        self._write_hw(False)

    def close(self):
        """레이저를 끄고 GPIO 핸들을 해제합니다."""
        if self._handle is not None:
            try:
                self._write_hw(False)
                lgpio.gpio_free(self._handle, self.gpio_pin)
            finally:
                lgpio.gpiochip_close(self._handle)
                self._handle = None


# =============================================================================
# 4. Homography 캘리브레이터 (calibrator)
# =============================================================================

class TurretCalibrator:
    """정규화 픽셀 좌표(0~1)를 서보 각도(pan, tilt)로 변환합니다."""

    def __init__(self, points=None):
        self.points = []
        self.homography = None
        self._src = None
        self._residuals = None
        if points:
            self.set_points(points)

    def set_points(self, points):
        self.points = [
            {
                "u": float(p["u"]),
                "v": float(p["v"]),
                "pan": float(p["pan"]),
                "tilt": float(p["tilt"]),
            }
            for p in points
        ]
        self._fit()

    def clear(self):
        self.points = []
        self.homography = None
        self._src = None
        self._residuals = None

    def upsert_point(self, u, v, pan, tilt, tol_deg=0.5):
        """동일 각도 포인트가 있으면 갱신, 없으면 추가 후 변환 행렬을 재계산합니다."""
        for p in self.points:
            if abs(p["pan"] - pan) <= tol_deg and abs(p["tilt"] - tilt) <= tol_deg:
                p["u"], p["v"], p["pan"], p["tilt"] = float(u), float(v), float(pan), float(tilt)
                self._fit()
                return
        self.points.append({"u": float(u), "v": float(v), "pan": float(pan), "tilt": float(tilt)})
        self._fit()

    def _fit(self):
        self.homography = None
        self._src = None
        self._residuals = None
        if len(self.points) < 4:
            return
        src = np.array([[p["u"], p["v"]] for p in self.points], dtype=np.float64)
        dst = np.array([[p["pan"], p["tilt"]] for p in self.points], dtype=np.float64)
        if np.ptp(src[:, 0]) < 1e-3 or np.ptp(src[:, 1]) < 1e-3:
            return
        H, _ = cv2.findHomography(src, dst, 0)
        if H is not None and np.isfinite(H).all():
            base = cv2.perspectiveTransform(src.reshape(-1, 1, 2), H).reshape(-1, 2)
            if np.isfinite(base).all():
                self._src = src
                self._residuals = dst - base
            self.homography = H

    @property
    def is_calibrated(self):
        return self.homography is not None

    def predict(self, u, v, servo_cfg):
        """정규화 픽셀(u, v)을 제한된 서보 각도(pan, tilt)로 변환합니다."""
        pan_min, pan_max = float(servo_cfg["pan_min"]), float(servo_cfg["pan_max"])
        tilt_min, tilt_max = float(servo_cfg["tilt_min"]), float(servo_cfg["tilt_max"])

        if self.homography is not None:
            u_c = max(0.0, min(1.0, float(u)))
            v_c = max(0.0, min(1.0, float(v)))
            pt = np.array([[[u_c, v_c]]], dtype=np.float64)
            mapped = cv2.perspectiveTransform(pt, self.homography)[0][0]
            pan, tilt = float(mapped[0]), float(mapped[1])
            if self._src is not None and self._residuals is not None:
                d2 = np.sum((self._src - np.array([u_c, v_c], dtype=np.float64)) ** 2, axis=1) + 0.001
                w = 1.0 / d2
                corr = (w[:, None] * self._residuals).sum(axis=0) / np.sum(w)
                pan += float(corr[0])
                tilt += float(corr[1])
        else:
            pan = float(servo_cfg["pan_center"]) + (0.5 - float(u)) * (pan_max - pan_min)
            tilt = tilt_min + float(v) * (tilt_max - tilt_min)

        pan = max(pan_min, min(pan_max, pan))
        tilt = max(tilt_min, min(tilt_max, tilt))
        return pan, tilt

    @staticmethod
    def build_grid(servo_cfg, margin_ratio=0.12):
        """3x3 캘리브레이션용 (pan, tilt) 각도 목록을 생성합니다."""
        p0, p1 = float(servo_cfg["pan_min"]), float(servo_cfg["pan_max"])
        t0, t1 = float(servo_cfg["tilt_min"]), float(servo_cfg["tilt_max"])
        pm = (p1 - p0) * margin_ratio
        tm = (t1 - t0) * margin_ratio
        pans = [round(p0 + pm, 1), round((p0 + p1) / 2.0, 1), round(p1 - pm, 1)]
        tilts = [round(t0 + tm, 1), round((t0 + t1) / 2.0, 1), round(t1 - tm, 1)]
        grid = []
        for t in tilts:
            for p in pans:
                grid.append((p, t))
        return grid


# =============================================================================
# 5. Pi Camera V2 비전 처리기 (vision)
# =============================================================================

_MORPH_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


class CameraVision:
    """Picamera2 단일 640x480 RGB888 스트림 기반 고속 비전 처리기."""

    def __init__(self, cam_cfg):
        self.lores_size = tuple(cam_cfg.get("lores_size", (640, 480)))
        self.fps = int(cam_cfg.get("fps", 40))
        self.hflip = bool(cam_cfg.get("hflip", False))
        self.vflip = bool(cam_cfg.get("vflip", False))

        self.picam2 = Picamera2()
        config = self.picam2.create_video_configuration(
            main={"size": self.lores_size, "format": "RGB888"},
            buffer_count=2,
        )
        self.picam2.configure(config)
        frame_us = int(1_000_000 / max(1, self.fps))
        self.picam2.set_controls({"FrameDurationLimits": (frame_us, frame_us)})
        self.picam2.start()
        self.wb_locked = False

    def set_wb_lock(self, lock):
        """화이트밸런스(AWB)와 자동노출(AE)을 현재 값으로 고정/해제합니다."""
        if lock:
            meta = self.picam2.capture_metadata()
            controls = {"AeEnable": False, "AwbEnable": False}
            if "ExposureTime" in meta:
                controls["ExposureTime"] = int(meta["ExposureTime"])
            if "AnalogueGain" in meta:
                controls["AnalogueGain"] = float(meta["AnalogueGain"])
            if "ColourGains" in meta:
                cg = meta["ColourGains"]
                controls["ColourGains"] = (float(cg[0]), float(cg[1]))
            self.picam2.set_controls(controls)
            self.wb_locked = True
        else:
            self.picam2.set_controls({"AeEnable": True, "AwbEnable": True})
            self.wb_locked = False
        return self.wb_locked

    def close(self):
        try:
            self.picam2.stop()
        except Exception:
            pass
        try:
            self.picam2.close()
        except Exception:
            pass

    def capture_bgr(self):
        """RGB888(OpenCV BGR 바이트 순서) 프레임을 읽어 반전 처리 후 반환합니다."""
        bgr = self.picam2.capture_array("main")
        if self.hflip and self.vflip:
            bgr = cv2.flip(bgr, -1)
        elif self.hflip:
            bgr = cv2.flip(bgr, 1)
        elif self.vflip:
            bgr = cv2.flip(bgr, 0)
        return bgr

    @staticmethod
    def _detect_in_region(region_bgr, hsv_cfg, off_x, off_y, full_w, full_h):
        hsv = cv2.cvtColor(region_bgr, cv2.COLOR_BGR2HSV)

        h_min, h_max = int(hsv_cfg["h_min"]), int(hsv_cfg["h_max"])
        s_min, s_max = int(hsv_cfg["s_min"]), int(hsv_cfg["s_max"])
        v_min, v_max = int(hsv_cfg["v_min"]), int(hsv_cfg["v_max"])

        if h_min <= h_max:
            mask = cv2.inRange(hsv, (h_min, s_min, v_min), (h_max, s_max, v_max))
        else:
            m1 = cv2.inRange(hsv, (h_min, s_min, v_min), (179, s_max, v_max))
            m2 = cv2.inRange(hsv, (0, s_min, v_min), (h_max, s_max, v_max))
            mask = cv2.bitwise_or(m1, m2)

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, _MORPH_KERNEL, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, _MORPH_KERNEL, iterations=1)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_radius = float(hsv_cfg.get("min_radius", 8))
        max_radius = float(hsv_cfg.get("max_radius", 140))
        min_area = math.pi * (min_radius ** 2)
        min_circ = float(hsv_cfg.get("min_circularity", 0.50))

        best = None
        best_score = 0.0
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < min_area:
                continue
            perim = cv2.arcLength(cnt, True)
            if perim <= 0:
                continue
            circularity = (4.0 * math.pi * area) / (perim * perim)
            if circularity < min_circ:
                continue
            (cx, cy), radius = cv2.minEnclosingCircle(cnt)
            if radius < min_radius or radius > max_radius:
                continue
            fill_ratio = area / (math.pi * (radius ** 2))
            if min_circ >= 0.30 and fill_ratio < 0.50:
                continue
            _, _, bw, bh = cv2.boundingRect(cnt)
            if bw <= 0 or bh <= 0 or max(bw / bh, bh / bw) > 1.60:
                continue
            score = area * (min(1.0, circularity) ** 3) * min(1.0, fill_ratio)
            if score > best_score:
                best_score = score
                abs_cx = float(cx + off_x)
                abs_cy = float(cy + off_y)
                best = {
                    "u": float(abs_cx / full_w),
                    "v": float(abs_cy / full_h),
                    "cx": abs_cx,
                    "cy": abs_cy,
                    "radius": float(radius),
                    "circularity": round(float(circularity), 3),
                    "area": float(area),
                }
        return best, mask

    @classmethod
    def detect_tennis_ball(cls, bgr, hsv_cfg, roi_hint=None, need_mask=False):
        """ROI 우선 탐색 + 전체 프레임 폴백으로 고속 테니스공 검출."""
        h_img, w_img = bgr.shape[:2]
        if not need_mask and roi_hint is not None:
            rx, ry, rw, rh = roi_hint
            x0 = max(0, int(rx))
            y0 = max(0, int(ry))
            x1 = min(w_img, int(rx + rw))
            y1 = min(h_img, int(ry + rh))
            if (x1 - x0) >= 24 and (y1 - y0) >= 24:
                best, mask = cls._detect_in_region(bgr[y0:y1, x0:x1], hsv_cfg, x0, y0, w_img, h_img)
                if best is not None:
                    return best, mask
        return cls._detect_in_region(bgr, hsv_cfg, 0, 0, w_img, h_img)

    @staticmethod
    def detect_laser_dot(on_bgr, off_bgr=None):
        """캘리브레이션용 레이저 점(빨간/밝은 점) 위치를 검출합니다."""
        h_img, w_img = on_bgr.shape[:2]
        if off_bgr is not None:
            diff = cv2.subtract(on_bgr, off_bgr)
            _, _, r = cv2.split(diff)
            score = cv2.addWeighted(r, 0.7, cv2.cvtColor(diff, cv2.COLOR_BGR2GRAY), 0.3, 0)
            score = cv2.GaussianBlur(score, (5, 5), 0)
            _, max_val, _, max_loc = cv2.minMaxLoc(score)
            if max_val >= 24:
                return {
                    "u": float(max_loc[0] / w_img),
                    "v": float(max_loc[1] / h_img),
                    "cx": float(max_loc[0]),
                    "cy": float(max_loc[1]),
                    "strength": float(max_val),
                }

        work = on_bgr.copy()
        work[:35, :] = 0
        _, g, r = cv2.split(work)
        rg = np.maximum(0, r.astype(np.int16) - g.astype(np.int16)).astype(np.float32)
        halo = cv2.GaussianBlur(rg, (7, 7), 0)
        score = halo * (0.1 + (r >= 235).astype(np.float32))
        _, max_val, _, max_loc = cv2.minMaxLoc(score)
        if max_val < 18.0:
            return None
        return {
            "u": float(max_loc[0] / w_img),
            "v": float(max_loc[1] / h_img),
            "cx": float(max_loc[0]),
            "cy": float(max_loc[1]),
            "strength": float(max_val),
        }

    @staticmethod
    def sample_hsv(bgr, u, v, box_half=4):
        """클릭 지점 주변의 HSV 분포로 테니스공 임계값을 추천합니다."""
        h_img, w_img = bgr.shape[:2]
        cx = max(box_half, min(w_img - 1 - box_half, int(u * w_img)))
        cy = max(box_half, min(h_img - 1 - box_half, int(v * h_img)))
        patch = bgr[cy - box_half:cy + box_half + 1, cx - box_half:cx + box_half + 1]
        hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV).reshape(-1, 3)
        h_vals, s_vals, v_vals = hsv[:, 0], hsv[:, 1], hsv[:, 2]
        h_med = int(np.median(h_vals))
        s_low = int(np.percentile(s_vals, 20))
        v_low = int(np.percentile(v_vals, 20))
        return {
            "h_min": max(0, h_med - 10),
            "h_max": min(179, h_med + 10),
            "s_min": max(75, s_low - 25),
            "s_max": 255,
            "v_min": max(55, v_low - 35),
            "v_max": 255,
        }


# =============================================================================
# 6. 추적 상태 머신 & Flask 웹 서버 (tracker_app)
# =============================================================================

def clamp(val, lo, hi):
    return max(lo, min(hi, float(val)))


def move_towards(current, target, max_step, deadband):
    diff = target - current
    if abs(diff) <= deadband:
        return current, False
    if abs(diff) > max_step:
        diff = max_step if diff > 0 else -max_step
    return current + diff, True


class TrackerSystem:
    """비전 인식, 좌표 변환, 서보·레이저 제어 및 캘리브레이션 상태 머신."""

    def __init__(self):
        self.cfg = load_config()
        s_cfg = self.cfg["servo"]

        self.servo = PCA9685Servo(
            bus_num=int(s_cfg["bus"]),
            address=int(s_cfg["address"]),
            freq_hz=int(s_cfg["freq_hz"]),
        )
        self.laser = LaserController(
            gpio_pin=int(self.cfg["laser"]["gpio_pin"]),
            active_high=bool(self.cfg["laser"]["active_high"]),
        )
        self.vision = CameraVision(self.cfg["camera"])
        self.calibrator = TurretCalibrator(self.cfg["calibration"].get("points", []))

        self.lock = threading.RLock()
        self.frame_cond = threading.Condition()
        self.latest_bgr = None
        self.latest_jpeg = None
        self.latest_mask_jpeg = None

        self.mode = "MANUAL"
        self.state = "IDLE"
        self.view_mode = "normal"

        self.cur_pan = float(s_cfg["pan_center"])
        self.cur_tilt = float(s_cfg["tilt_center"])
        self._pan_dir = 1
        self._tilt_dir = 1
        self.target_pan = self.cur_pan
        self.target_tilt = self.cur_tilt
        if float(s_cfg.get("pan_backlash_deg", 0.0)) > 0 or float(s_cfg.get("tilt_backlash_deg", 0.0)) > 0:
            self._apply_servo(float(s_cfg["pan_min"]), float(s_cfg["tilt_min"]))
            time.sleep(0.18)
        self._apply_servo(self.cur_pan, self.cur_tilt)

        self.ema_uv = None
        self._vel_uv = (0.0, 0.0)
        self._prev_uv = None
        self._prev_uv_ts = None
        self._last_roi_hint = None
        self._last_jpeg_ts = 0.0
        self.last_seen_ts = 0.0
        self.lock_enter_ts = None
        self.last_ball = None
        self.fps = 0.0

        self.calib_grid = []
        self.calib_idx = 0
        self.calib_auto_running = False
        self.calib_msg = "대기 중"

        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _apply_servo(self, pan, tilt):
        s_cfg = self.cfg["servo"]
        p = clamp(pan, s_cfg["pan_min"], s_cfg["pan_max"])
        t = clamp(tilt, s_cfg["tilt_min"], s_cfg["tilt_max"])
        if p > self.cur_pan + 0.2:
            self._pan_dir = 1
        elif p < self.cur_pan - 0.2:
            self._pan_dir = -1
        if t > self.cur_tilt + 0.2:
            self._tilt_dir = 1
        elif t < self.cur_tilt - 0.2:
            self._tilt_dir = -1
        pan_b = max(0.0, float(s_cfg.get("pan_backlash_deg", 0.0)))
        tilt_b = max(0.0, float(s_cfg.get("tilt_backlash_deg", 0.0)))
        hw_p = clamp(p - (pan_b if self._pan_dir < 0 else 0.0), 0.0, 180.0)
        hw_t = clamp(t - (tilt_b if self._tilt_dir < 0 else 0.0), 0.0, 180.0)
        self.servo.set_angle(int(s_cfg["pan_channel"]), hw_p, min_us=int(s_cfg["min_us"]), max_us=int(s_cfg["max_us"]))
        self.servo.set_angle(int(s_cfg["tilt_channel"]), hw_t, min_us=int(s_cfg["min_us"]), max_us=int(s_cfg["max_us"]))
        self.cur_pan = p
        self.cur_tilt = t

    def _loop(self):
        last_ctrl_ts = 0.0
        while self._running:
            t0 = time.time()
            try:
                bgr = self.vision.capture_bgr()
            except Exception:
                time.sleep(0.02)
                continue

            with self.lock:
                self.latest_bgr = bgr
                hsv_cfg = dict(self.cfg["hsv_ball"])
                mode = self.mode
                view_mode = self.view_mode
                roi_hint = self._last_roi_hint

            ball, mask = self.vision.detect_tennis_ball(
                bgr,
                hsv_cfg,
                roi_hint=roi_hint,
                need_mask=(view_mode == "mask"),
            )

            with self.lock:
                self.last_ball = ball
                if ball is not None:
                    pad = max(48, int(ball["radius"] * 3.0))
                    self._last_roi_hint = (
                        int(ball["cx"] - pad),
                        int(ball["cy"] - pad),
                        int(pad * 2),
                        int(pad * 2),
                    )
                else:
                    self._last_roi_hint = None

                now = time.time()
                ctrl_period = 1.0 / max(1, int(self.cfg["tracking"]["control_hz"]))
                if mode == "TRACK" and (now - last_ctrl_ts) >= ctrl_period:
                    last_ctrl_ts = now
                    self._step_tracking(ball, now)
                elif mode == "MANUAL" and (now - last_ctrl_ts) >= ctrl_period:
                    last_ctrl_ts = now
                    self._step_manual()

                if (now - self._last_jpeg_ts) >= 0.05 or self.latest_jpeg is None:
                    self._last_jpeg_ts = now
                    annotated = self._draw_overlay(bgr.copy(), ball)
                    ok_a, buf_a = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 72])
                    if ok_a:
                        self.latest_jpeg = buf_a.tobytes()
                    if view_mode == "mask":
                        mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
                        ok_m, buf_m = cv2.imencode(".jpg", mask_bgr, [cv2.IMWRITE_JPEG_QUALITY, 68])
                        if ok_m:
                            self.latest_mask_jpeg = buf_m.tobytes()

                dt = max(1e-4, time.time() - t0)
                self.fps = round(0.8 * self.fps + 0.2 * (1.0 / dt), 1) if self.fps else round(1.0 / dt, 1)

            with self.frame_cond:
                self.frame_cond.notify_all()

    def _step_manual(self):
        s_cfg = self.cfg["servo"]
        new_p, mp = move_towards(self.cur_pan, self.target_pan, float(s_cfg["max_step_deg"]), 0.05)
        new_t, mt = move_towards(self.cur_tilt, self.target_tilt, float(s_cfg["max_step_deg"]), 0.05)
        if mp or mt:
            self._apply_servo(new_p, new_t)

    def _step_tracking(self, ball, now):
        s_cfg = self.cfg["servo"]
        t_cfg = self.cfg["tracking"]
        alpha = max(0.55, float(self.cfg["hsv_ball"].get("ema_alpha", 0.72)))
        lead_s = float(t_cfg.get("lead_time_s", 0.045))

        if ball is not None:
            self.last_seen_ts = now
            if self.ema_uv is None:
                self.ema_uv = (ball["u"], ball["v"])
                self._vel_uv = (0.0, 0.0)
            else:
                self.ema_uv = (
                    alpha * ball["u"] + (1.0 - alpha) * self.ema_uv[0],
                    alpha * ball["v"] + (1.0 - alpha) * self.ema_uv[1],
                )
                if self._prev_uv is not None and self._prev_uv_ts is not None:
                    dt_uv = now - self._prev_uv_ts
                    if 0.005 <= dt_uv <= 0.25:
                        raw_vu = max(-1.8, min(1.8, (self.ema_uv[0] - self._prev_uv[0]) / dt_uv))
                        raw_vv = max(-1.8, min(1.8, (self.ema_uv[1] - self._prev_uv[1]) / dt_uv))
                        self._vel_uv = (
                            0.5 * raw_vu + 0.5 * self._vel_uv[0],
                            0.5 * raw_vv + 0.5 * self._vel_uv[1],
                        )
            self._prev_uv = self.ema_uv
            self._prev_uv_ts = now

            lead_u = max(0.0, min(1.0, self.ema_uv[0] + self._vel_uv[0] * lead_s))
            lead_v = max(0.0, min(1.0, self.ema_uv[1] + self._vel_uv[1] * lead_s))
            pred_p, pred_t = self.calibrator.predict(lead_u, lead_v, s_cfg)
            self.target_pan, self.target_tilt = pred_p, pred_t

            new_p, mp = move_towards(self.cur_pan, pred_p, float(s_cfg["max_step_deg"]), float(s_cfg["deadband_deg"]))
            new_t, mt = move_towards(self.cur_tilt, pred_t, float(s_cfg["max_step_deg"]), float(s_cfg["deadband_deg"]))
            if mp or mt:
                self._apply_servo(new_p, new_t)

            err_deg = max(abs(pred_p - self.cur_pan), abs(pred_t - self.cur_tilt))
            if err_deg <= float(t_cfg["lock_tol_deg"]):
                if self.lock_enter_ts is None:
                    self.lock_enter_ts = now
                if (now - self.lock_enter_ts) >= float(t_cfg["lock_stable_s"]):
                    self.state = "LOCKED"
                    self.laser.set_on(True)
                else:
                    self.state = "TRACKING"
                    self.laser.set_on(False)
            else:
                self.lock_enter_ts = None
                self.state = "TRACKING"
                self.laser.set_on(False)
        else:
            self.laser.set_on(False)
            self.lock_enter_ts = None
            if (now - self.last_seen_ts) < float(t_cfg["lost_timeout_s"]) and self.last_seen_ts > 0:
                self.state = "LOST"
            else:
                self.ema_uv = None
                self._vel_uv = (0.0, 0.0)
                self._prev_uv = None
                self._prev_uv_ts = None
                self.state = "SEARCH"

    def _draw_overlay(self, img, ball):
        h, w = img.shape[:2]
        for idx, pt in enumerate(self.calibrator.points):
            px, py = int(pt["u"] * w), int(pt["v"] * h)
            cv2.drawMarker(img, (px, py), (255, 200, 0), cv2.MARKER_CROSS, 10, 1)
            cv2.putText(img, str(idx + 1), (px + 4, py - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 200, 0), 1)

        if ball is not None:
            cx, cy, r = int(ball["cx"]), int(ball["cy"]), int(ball["radius"])
            color = (0, 0, 255) if self.state == "LOCKED" else (0, 255, 0)
            pct = min(100, max(0, int(round(float(ball["circularity"]) * 100))))
            cv2.circle(img, (cx, cy), r, color, 2)
            cv2.circle(img, (cx, cy), 3, color, -1)
            cv2.putText(
                img,
                f"Ball {pct}%",
                (cx - r, max(16, cy - r - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                color,
                2,
            )

        badge = f"{self.mode} | {self.state} | P:{self.cur_pan:.1f} T:{self.cur_tilt:.1f} | {self.fps}fps"
        cv2.rectangle(img, (0, 0), (w, 28), (20, 20, 20), -1)
        cv2.putText(img, badge, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (230, 240, 255), 1)
        return img

    def set_mode(self, new_mode):
        new_mode = new_mode.upper()
        with self.lock:
            self.calib_auto_running = False
            if new_mode == "ESTOP":
                self.mode = "ESTOP"
                self.state = "ESTOP"
                self.laser.force_off()
                self.servo.release()
                return
            if new_mode == "CALIBRATE":
                s_cfg = self.cfg["servo"]
                margin = float(self.cfg["tracking"].get("calib_margin_ratio", 0.12))
                self.calib_grid = self.calibrator.build_grid(s_cfg, margin_ratio=margin)
                self.calib_idx = 0
                self.mode = "CALIBRATE"
                self.state = "CALIBRATING"
                self.laser.set_on(True)
                p, t = self.calib_grid[0]
                self.target_pan, self.target_tilt = p, t
                self._apply_servo(p, t)
                self.calib_msg = f"1/{len(self.calib_grid)} 이동 완료 ({p}°, {t}°) - 빨간 점 클릭 또는 자동스캔"
                return
            if new_mode == "TRACK":
                self.mode = "TRACK"
                self.state = "SEARCH"
                self.ema_uv = None
                self._vel_uv = (0.0, 0.0)
                self._prev_uv = None
                self._prev_uv_ts = None
                self._last_roi_hint = None
                self.lock_enter_ts = None
                self.laser.set_on(False)
                return
            self.mode = "MANUAL"
            self.state = "IDLE"
            self.laser.set_on(False)
            self._apply_servo(self.cur_pan, self.cur_tilt)

    def move_manual(self, pan, tilt):
        with self.lock:
            s_cfg = self.cfg["servo"]
            self.target_pan = clamp(pan, s_cfg["pan_min"], s_cfg["pan_max"])
            self.target_tilt = clamp(tilt, s_cfg["tilt_min"], s_cfg["tilt_max"])
            if self.mode != "ESTOP":
                self._apply_servo(self.target_pan, self.target_tilt)

    def handle_click(self, u, v, click_action):
        u, v = clamp(u, 0.0, 1.0), clamp(v, 0.0, 1.0)
        with self.lock:
            if click_action == "eyedropper":
                if self.latest_bgr is None:
                    return {"ok": False, "msg": "프레임 대기 중"}
                suggested = self.vision.sample_hsv(self.latest_bgr, u, v)
                self.cfg["hsv_ball"].update(suggested)
                save_config(self.cfg)
                return {"ok": True, "hsv": suggested}

            if self.mode == "CALIBRATE" and self.calib_grid:
                p, t = self.calib_grid[self.calib_idx]
                self.calibrator.upsert_point(u, v, p, t)
                self.cfg["calibration"]["points"] = self.calibrator.points
                save_config(self.cfg)
                if self.calib_idx + 1 < len(self.calib_grid):
                    self.calib_idx += 1
                    np_deg, nt_deg = self.calib_grid[self.calib_idx]
                    self._apply_servo(np_deg, nt_deg)
                    self.calib_msg = f"{self.calib_idx + 1}/{len(self.calib_grid)} ({np_deg}°, {nt_deg}°) 점 클릭"
                else:
                    self.calib_msg = f"캘리브레이션 완료 ({len(self.calibrator.points)}점)! TRACK 모드로 전환하세요."
                return {"ok": True, "msg": self.calib_msg, "calibrated": self.calibrator.is_calibrated}

            if self.mode == "MANUAL":
                p, t = self.calibrator.predict(u, v, self.cfg["servo"])
                self.target_pan, self.target_tilt = p, t
                self._apply_servo(p, t)
                return {"ok": True, "pan": round(p, 1), "tilt": round(t, 1)}

            return {"ok": False, "msg": "현재 모드에서는 클릭 이동이 비활성화됨"}

    def start_auto_calibration(self):
        with self.lock:
            if self.calib_auto_running:
                return False
            self.set_mode("CALIBRATE")
            if not self.laser.armed:
                self.calib_msg = "자동 스캔 실패: 먼저 '레이저 무장(ARM)'을 켜주세요."
                return False
            self.calib_auto_running = True
            self.calibrator.clear()

        def _worker():
            try:
                for idx, (p, t) in enumerate(list(self.calib_grid)):
                    need_prestep = False
                    with self.lock:
                        if not self.calib_auto_running or self.mode != "CALIBRATE":
                            return
                        self.calib_idx = idx
                        self.laser.set_on(False)
                        s_cfg = self.cfg["servo"]
                        if idx == 0 or p < self.cur_pan - 0.1 or t < self.cur_tilt - 0.1:
                            need_prestep = True
                            self._apply_servo(
                                max(float(s_cfg["pan_min"]), p - 4.0),
                                max(float(s_cfg["tilt_min"]), t - 6.0),
                            )
                        self.calib_msg = f"자동 스캔 {idx + 1}/{len(self.calib_grid)} ({p}°, {t}°) ..."
                    if need_prestep:
                        time.sleep(0.22)
                    with self.lock:
                        if not self.calib_auto_running or self.mode != "CALIBRATE":
                            return
                        self._apply_servo(p, t)
                    time.sleep(0.32)
                    with self.lock:
                        off_bgr = None if self.latest_bgr is None else self.latest_bgr.copy()
                        self.laser.set_on(True)
                    time.sleep(0.22)
                    with self.lock:
                        on_bgr = None if self.latest_bgr is None else self.latest_bgr.copy()
                    if on_bgr is None or off_bgr is None:
                        continue
                    dot = self.vision.detect_laser_dot(on_bgr, off_bgr)
                    with self.lock:
                        if dot is not None:
                            self.calibrator.upsert_point(dot["u"], dot["v"], p, t)
                            self.cfg["calibration"]["points"] = self.calibrator.points
                            save_config(self.cfg)
                        else:
                            self.calib_msg = f"{idx + 1}번 점 자동 미검출 - 화면에서 빨간 점을 클릭해 수동 지정하세요."
                            self.calib_auto_running = False
                            return
                with self.lock:
                    self.calib_msg = f"자동 캘리브레이션 완료 ({len(self.calibrator.points)}점, 행렬={'OK' if self.calibrator.is_calibrated else '부족'})"
            finally:
                with self.lock:
                    self.calib_auto_running = False

        threading.Thread(target=_worker, daemon=True).start()
        return True

    def get_status(self):
        with self.lock:
            return {
                "mode": self.mode,
                "state": self.state,
                "view_mode": self.view_mode,
                "pan": round(self.cur_pan, 1),
                "tilt": round(self.cur_tilt, 1),
                "armed": self.laser.armed,
                "laser_on": self.laser.is_on,
                "fps": self.fps,
                "wb_locked": self.vision.wb_locked,
                "ball": self.last_ball,
                "calibrated": self.calibrator.is_calibrated,
                "calib_points": len(self.calibrator.points),
                "calib_msg": self.calib_msg,
                "servo": self.cfg["servo"],
                "hsv_ball": self.cfg["hsv_ball"],
            }

    def shutdown(self):
        self._running = False
        self.calib_auto_running = False
        try:
            self.laser.close()
        except Exception:
            pass
        try:
            self.servo.release()
        except Exception:
            pass
        try:
            self.servo.close()
        except Exception:
            pass
        try:
            self.vision.close()
        except Exception:
            pass


HTML_PAGE = """<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Laser Tennis-Ball Tracker</title>
<style>
  body { font-family: system-ui, sans-serif; background:#11161d; color:#e6edf3; margin:0; padding:16px; }
  .wrap { display:flex; flex-wrap:wrap; gap:16px; max-width:1200px; margin:auto; }
  .cam { flex:1 1 640px; }
  .panel { flex:1 1 320px; background:#19212c; padding:14px; border-radius:10px; }
  img { width:100%; max-width:640px; border-radius:8px; border:1px solid #2d3846; cursor:crosshair; display:block; }
  .row { display:flex; gap:8px; flex-wrap:wrap; margin:8px 0; align-items:center; }
  button { background:#273445; color:#fff; border:1px solid #3c4d63; padding:7px 12px; border-radius:6px; cursor:pointer; }
  button:hover { background:#33455c; }
  button.active { background:#1f6feb; border-color:#58a6ff; }
  button.danger { background:#9e2a2b; border-color:#f85149; }
  button.arm-on { background:#b62324; border-color:#ff7b72; font-weight:700; }
  label { font-size:13px; display:flex; justify-content:space-between; width:100%; margin-top:6px; }
  input[type=range] { width:100%; }
  .stat { font-family:monospace; font-size:13px; background:#0d1117; padding:8px; border-radius:6px; margin-top:8px; }
</style>
</head>
<body>
<div class="wrap">
  <div class="cam">
    <div class="row">
      <strong>Laser Targeting &amp; Tracking</strong>
      <button onclick="setView('normal')" id="v_normal">원본 영상</button>
      <button onclick="setView('mask')" id="v_mask">HSV 마스크</button>
      <button onclick="toggleEyedropper()" id="btn_eye">스포이드(공 색 추출): OFF</button>
      <button onclick="toggleWbLock()" id="btn_wb">색감/노출 고정: OFF</button>
    </div>
    <img id="stream" src="/video_feed">
    <div class="stat" id="stat">연결 중...</div>
  </div>
  <div class="panel">
    <div class="row">
      <button onclick="setMode('MANUAL')" id="m_MANUAL">MANUAL</button>
      <button onclick="setMode('TRACK')" id="m_TRACK">TRACK</button>
      <button onclick="setMode('CALIBRATE')" id="m_CALIBRATE">CALIBRATE</button>
      <button class="danger" onclick="setMode('ESTOP')">E-STOP</button>
    </div>
    <div class="row">
      <button id="btn_arm" onclick="toggleArm()">레이저 무장(ARM): OFF</button>
      <button id="btn_laser" onclick="toggleLaser()">수동 레이저: OFF</button>
    </div>
    <div id="calib_box" style="background:#121820;padding:8px;border-radius:6px;margin:8px 0;font-size:13px;">
      <div>캘리브레이션: <span id="calib_info">-</span></div>
      <div class="row">
        <button onclick="autoCalib()">자동 9점 스캔</button>
        <button onclick="clearCalib()">초기화</button>
      </div>
    </div>
    <hr style="border-color:#2d3846">
    <label>Pan 좌우 (CH1, 0°=정면): <span id="lbl_pan">0.0° (서보 90.0°)</span></label>
    <input type="range" id="sl_pan" min="50" max="130" step="0.5" value="90" oninput="sendManual()">
    <label>Tilt 하향 (CH2, 0°=수평): <span id="lbl_tilt">0.0° (서보 90.0°)</span></label>
    <input type="range" id="sl_tilt" min="90" max="130" step="0.5" value="90" oninput="sendManual()">
    <hr style="border-color:#2d3846">
    <label>H min/max: <span id="lbl_h">24~48</span></label>
    <input type="range" id="h_min" min="0" max="179" value="24" oninput="sendHsv()">
    <input type="range" id="h_max" min="0" max="179" value="48" oninput="sendHsv()">
    <label>S min / V min: <span id="lbl_sv">85 / 65</span></label>
    <input type="range" id="s_min" min="0" max="255" value="85" oninput="sendHsv()">
    <input type="range" id="v_min" min="0" max="255" value="65" oninput="sendHsv()">
    <label>최소 원형 일치율: <span id="lbl_circ">45%</span></label>
    <input type="range" id="min_circ" min="0" max="95" step="5" value="45" oninput="sendHsv()">
    <div class="row"><button onclick="saveCfg()">현재 설정 저장</button></div>
  </div>
</div>
<script>
let state = null, eyedropper = false, editingHsv = false;
const img = document.getElementById('stream');

async function api(url, body=null) {
  const opt = body ? {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)} : {};
  return await (await fetch(url, opt)).json();
}
function setMode(m) { api('/api/mode', {mode:m}); }
function setView(v) { api('/api/view', {view:v}); }
function toggleArm() { if (state) api('/api/arm', {armed: !state.armed}); }
function toggleLaser() { if (state) api('/api/laser', {on: !state.laser_on}); }
function autoCalib() { api('/api/calib/auto', {}); }
function clearCalib() { api('/api/calib/clear', {}); }
function saveCfg() { api('/api/save', {}).then(() => alert('config.json 저장 완료')); }
function toggleWbLock() { if (state) api("/api/wb_lock", {lock: !state.wb_locked}); }
function toggleEyedropper() {
  eyedropper = !eyedropper;
  document.getElementById('btn_eye').textContent = '스포이드(공 색 추출): ' + (eyedropper ? 'ON' : 'OFF');
  document.getElementById('btn_eye').classList.toggle('active', eyedropper);
}
function fmtRel(val, center) {
  const r = +(val - center).toFixed(1);
  const s = r > 0 ? `+${r.toFixed(1)}` : `${r.toFixed(1)}`;
  return `${s}° (서보 ${(+val).toFixed(1)}°)`;
}
function sendManual() {
  const p = parseFloat(sl_pan.value), t = parseFloat(sl_tilt.value);
  const pc = state ? state.servo.pan_center : 90, tc = state ? state.servo.tilt_center : 90;
  lbl_pan.textContent = fmtRel(p, pc); lbl_tilt.textContent = fmtRel(t, tc);
  api('/api/manual', {pan:p, tilt:t});
}
function sendHsv() {
  editingHsv = true;
  const circPct = +min_circ.value;
  const body = {h_min:+h_min.value, h_max:+h_max.value, s_min:+s_min.value, v_min:+v_min.value, min_circularity: +(circPct / 100).toFixed(2)};
  lbl_h.textContent = `${body.h_min}~${body.h_max}`;
  lbl_sv.textContent = `${body.s_min} / ${body.v_min}`;
  lbl_circ.textContent = `${circPct}%`;
  api('/api/hsv', body).finally(() => setTimeout(() => editingHsv=false, 300));
}
img.addEventListener('click', async e => {
  const r = img.getBoundingClientRect();
  const u = (e.clientX - r.left) / r.width;
  const v = (e.clientY - r.top) / r.height;
  const res = await api('/api/click', {u, v, action: eyedropper ? 'eyedropper' : 'default'});
  if (eyedropper && res.ok) { toggleEyedropper(); editingHsv = false; }
});
async function poll() {
  try {
    state = await api('/api/status');
    ['MANUAL','TRACK','CALIBRATE'].forEach(m => document.getElementById('m_'+m).classList.toggle('active', state.mode===m));
    document.getElementById('v_normal').classList.toggle('active', state.view_mode==='normal');
    document.getElementById('v_mask').classList.toggle('active', state.view_mode==='mask');
    btn_wb.textContent = '색감/노출 고정: ' + (state.wb_locked ? 'ON' : 'OFF');
    btn_wb.classList.toggle('active', !!state.wb_locked);
    btn_arm.textContent = '레이저 무장(ARM): ' + (state.armed ? 'ON' : 'OFF');
    btn_arm.classList.toggle('arm-on', state.armed);
    btn_laser.textContent = '수동 레이저: ' + (state.laser_on ? 'ON' : 'OFF');
    sl_pan.min = state.servo.pan_min; sl_pan.max = state.servo.pan_max;
    sl_tilt.min = state.servo.tilt_min; sl_tilt.max = state.servo.tilt_max;
    if (state.mode !== 'MANUAL') {
      sl_pan.value = state.pan; sl_tilt.value = state.tilt;
    }
    lbl_pan.textContent = fmtRel(state.pan, state.servo.pan_center);
    lbl_tilt.textContent = fmtRel(state.tilt, state.servo.tilt_center);
    if (!editingHsv) {
      h_min.value = state.hsv_ball.h_min; h_max.value = state.hsv_ball.h_max;
      s_min.value = state.hsv_ball.s_min; v_min.value = state.hsv_ball.v_min;
      const circPct = Math.round((state.hsv_ball.min_circularity || 0) * 100);
      min_circ.value = circPct;
      lbl_h.textContent = `${state.hsv_ball.h_min}~${state.hsv_ball.h_max}`;
      lbl_sv.textContent = `${state.hsv_ball.s_min} / ${state.hsv_ball.v_min}`;
      lbl_circ.textContent = `${circPct}%`;
    }
    calib_info.textContent = `${state.calib_points}점 (행렬:${state.calibrated?'OK':'미완료'}) - ${state.calib_msg}`;
    const rp = (state.pan - state.servo.pan_center).toFixed(1);
    const rt = (state.tilt - state.servo.tilt_center).toFixed(1);
    stat.textContent = `MODE=${state.mode} | STATE=${state.state} | PAN=${rp>0?'+':''}${rp}°(${state.pan}°) TILT=${rt>0?'+':''}${rt}°(${state.tilt}°) | LASER=${state.laser_on?'ON':'OFF'} | ${state.fps} FPS`;
  } catch (e) {}
  setTimeout(poll, 250);
}
poll();
</script>
</body>
</html>
"""

app = Flask(__name__)
sys_mgr = None


@app.route("/")
def index():
    return render_template_string(HTML_PAGE)


@app.route("/video_feed")
def video_feed():
    def gen():
        while True:
            with sys_mgr.frame_cond:
                sys_mgr.frame_cond.wait(timeout=1.0)
                with sys_mgr.lock:
                    data = sys_mgr.latest_mask_jpeg if sys_mgr.view_mode == "mask" else sys_mgr.latest_jpeg
            if data:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + data + b"\r\n"

    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/api/status")
def api_status():
    return jsonify(sys_mgr.get_status())


@app.route("/api/mode", methods=["POST"])
def api_mode():
    data = request.get_json(force=True)
    sys_mgr.set_mode(data.get("mode", "MANUAL"))
    return jsonify(sys_mgr.get_status())


@app.route("/api/wb_lock", methods=["POST"])
def api_wb_lock():
    data = request.get_json(force=True)
    with sys_mgr.lock:
        sys_mgr.vision.set_wb_lock(bool(data.get("lock", False)))
    return jsonify(sys_mgr.get_status())


@app.route("/api/view", methods=["POST"])
def api_view():
    data = request.get_json(force=True)
    with sys_mgr.lock:
        sys_mgr.view_mode = "mask" if data.get("view") == "mask" else "normal"
    return jsonify(ok=True)


@app.route("/api/arm", methods=["POST"])
def api_arm():
    data = request.get_json(force=True)
    with sys_mgr.lock:
        sys_mgr.laser.set_armed(bool(data.get("armed", False)))
    return jsonify(sys_mgr.get_status())


@app.route("/api/laser", methods=["POST"])
def api_laser():
    data = request.get_json(force=True)
    with sys_mgr.lock:
        if sys_mgr.mode in ("MANUAL", "CALIBRATE"):
            sys_mgr.laser.set_on(bool(data.get("on", False)))
    return jsonify(sys_mgr.get_status())


@app.route("/api/manual", methods=["POST"])
def api_manual():
    data = request.get_json(force=True)
    sys_mgr.move_manual(data.get("pan", 90.0), data.get("tilt", 90.0))
    return jsonify(ok=True)


@app.route("/api/hsv", methods=["POST"])
def api_hsv():
    data = request.get_json(force=True)
    with sys_mgr.lock:
        for k in ("h_min", "h_max", "s_min", "s_max", "v_min", "v_max"):
            if k in data:
                sys_mgr.cfg["hsv_ball"][k] = int(data[k])
        if "min_circularity" in data:
            sys_mgr.cfg["hsv_ball"]["min_circularity"] = max(0.0, min(1.0, float(data["min_circularity"])))
    return jsonify(ok=True)


@app.route("/api/click", methods=["POST"])
def api_click():
    data = request.get_json(force=True)
    return jsonify(sys_mgr.handle_click(data.get("u", 0.5), data.get("v", 0.5), data.get("action", "default")))


@app.route("/api/calib/auto", methods=["POST"])
def api_calib_auto():
    ok = sys_mgr.start_auto_calibration()
    return jsonify(ok=ok, status=sys_mgr.get_status())


@app.route("/api/calib/clear", methods=["POST"])
def api_calib_clear():
    with sys_mgr.lock:
        sys_mgr.calibrator.clear()
        sys_mgr.cfg["calibration"]["points"] = []
        save_config(sys_mgr.cfg)
        sys_mgr.calib_msg = "초기화됨"
    return jsonify(ok=True)


@app.route("/api/save", methods=["POST"])
def api_save():
    with sys_mgr.lock:
        save_config(sys_mgr.cfg)
    return jsonify(ok=True)


def main():
    global sys_mgr
    sys_mgr = TrackerSystem()

    def _handle_sig(signum, frame):
        sys_mgr.shutdown()
        os._exit(0)

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)
    atexit.register(sys_mgr.shutdown)

    try:
        app.run(host="0.0.0.0", port=5000, threaded=True)
    finally:
        sys_mgr.shutdown()


if __name__ == "__main__":
    main()
