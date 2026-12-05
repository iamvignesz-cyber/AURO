"""Configuration dataclasses and strict input validators."""
from __future__ import annotations

import json
import math
import pathlib
import re
import urllib.parse
from dataclasses import dataclass, field
from typing import Any

DEFAULT_CONFIG_PATH = pathlib.Path(__file__).resolve().parent.parent / "config.json"
_PORT_RE = re.compile(r"^(?:auto|/dev/tty(?:ACM|USB|S|AMA)\d+|/dev/pts/\d+|COM\d+)$")
_V4L_RE = re.compile(r"^/dev/(?:video\d+|v4l/by-(?:id|path)/[A-Za-z0-9._:-]+)$")
_VIDEO_EXTS = {".avi", ".mp4", ".mkv", ".mjpg"}


@dataclass(frozen=True)
class PidConfig:
    """PID steering controller parameters."""

    kp: float = 0.28
    ki: float = 0.015
    kd: float = 0.08
    integral_limit: float = 180.0

    def __post_init__(self) -> None:
        vals = (self.kp, self.ki, self.kd, self.integral_limit)
        if not all(math.isfinite(v) and v >= 0.0 for v in vals):
            raise ValueError("PID gains and integral_limit must be finite and >= 0")


@dataclass(frozen=True)
class RobotConfig:
    """Complete configuration for vision, control, safety, and diagnostics HUD."""

    green_lo: tuple[int, int, int] = (35, 55, 45)
    green_hi: tuple[int, int, int] = (95, 255, 255)
    width: int = 320
    height: int = 240
    near_top: int = 170
    near_bot: int = 240
    far_top: int = 90
    far_bot: int = 170
    min_pixels: int = 300
    band_min_area: int = 80
    center_offset: float = 0.0
    out_tol_px: float = 30.0
    in_tol_px: float = 15.0
    forward_pwm: int = 150
    max_pwm: int = 175
    min_pwm: int = 130
    pivot_pwm: int = 135
    max_pwm_step: int = 40
    pid: PidConfig = field(default_factory=PidConfig)
    settle_s: float = 0.35
    recentre_timeout_s: float = 12.0
    line_loss_grace_frames: int = 2
    stop_cm: int = 20
    cmd_ms: int = 200
    frame_timeout_s: float = 0.5
    web_host: str = "127.0.0.1"
    web_port: int = 8080

    def __post_init__(self) -> None:
        if not (64 <= self.width <= 1920 and 64 <= self.height <= 1080):
            raise ValueError("Invalid frame dimensions")
        if not (0 <= self.far_top < self.far_bot <= self.near_top < self.near_bot <= self.height):
            raise ValueError("Invalid band boundaries")
        if not (0 <= self.min_pwm <= self.max_pwm <= 255):
            raise ValueError("Invalid PWM limits")
        if not (self.min_pwm <= self.forward_pwm <= self.max_pwm and 0 <= self.pivot_pwm <= self.max_pwm):
            raise ValueError("forward_pwm and pivot_pwm must stay within PWM limits")
        if self.max_pwm_step <= 0:
            raise ValueError("max_pwm_step must be > 0")
        if self.min_pixels < 0 or self.band_min_area < 0 or self.line_loss_grace_frames < 0:
            raise ValueError("Pixel thresholds and grace frames must be >= 0")
        if not (1 <= self.stop_cm <= 400):
            raise ValueError("stop_cm must be within 1..400 cm")
        if not (1 <= self.cmd_ms <= 500):
            raise ValueError("cmd_ms must be within 1..500 ms watchdog")
        if not (1 <= self.web_port <= 65535):
            raise ValueError("web_port must be 1..65535")
        if not all(
            math.isfinite(v)
            for v in (
                self.center_offset,
                self.out_tol_px,
                self.in_tol_px,
                self.settle_s,
                self.recentre_timeout_s,
                self.frame_timeout_s,
            )
        ):
            raise ValueError("Numeric tolerances and timeouts must be finite")
        if not (0.0 <= self.in_tol_px <= self.out_tol_px):
            raise ValueError("Require 0 <= in_tol_px <= out_tol_px")
        if self.settle_s < 0.0 or self.recentre_timeout_s <= 0.0 or self.frame_timeout_s <= 0.0:
            raise ValueError("Timeouts must be positive")
        for idx, (lo_v, hi_v) in enumerate(zip(self.green_lo, self.green_hi, strict=True)):
            max_v = 179 if idx == 0 else 255
            if not (0 <= lo_v <= hi_v <= max_v):
                raise ValueError("Invalid HSV bounds in green_lo/green_hi")


def load_config(path: str | pathlib.Path | None = None) -> RobotConfig:
    """Load and validate RobotConfig from JSON file."""
    cfg_path = pathlib.Path(path) if path else DEFAULT_CONFIG_PATH
    with open(cfg_path, "r", encoding="utf-8") as fh:
        raw_obj: Any = json.load(fh)
    if not isinstance(raw_obj, dict):
        raise ValueError("Config root must be a JSON object")
    raw: dict[str, Any] = raw_obj
    pid_raw = raw.get("pid", {})
    if not isinstance(pid_raw, dict):
        raise ValueError("Config 'pid' field must be a JSON object")
    pid = PidConfig(
        kp=float(pid_raw.get("kp", 0.28)),
        ki=float(pid_raw.get("ki", 0.015)),
        kd=float(pid_raw.get("kd", 0.08)),
        integral_limit=float(pid_raw.get("integral_limit", 180.0)),
    )
    raw_lo = raw.get("green_lo", [35, 55, 45])
    raw_hi = raw.get("green_hi", [95, 255, 255])
    if not isinstance(raw_lo, list) or not isinstance(raw_hi, list):
        raise ValueError("green_lo and green_hi must be 3-element arrays")
    lo = tuple(int(x) for x in raw_lo)
    hi = tuple(int(x) for x in raw_hi)
    if len(lo) != 3 or len(hi) != 3:
        raise ValueError("green_lo and green_hi must have 3 HSV components")
    return RobotConfig(
        green_lo=(lo[0], lo[1], lo[2]),
        green_hi=(hi[0], hi[1], hi[2]),
        width=int(raw.get("width", 320)),
        height=int(raw.get("height", 240)),
        near_top=int(raw.get("near_top", 170)),
        near_bot=int(raw.get("near_bot", 240)),
        far_top=int(raw.get("far_top", 90)),
        far_bot=int(raw.get("far_bot", 170)),
        min_pixels=int(raw.get("min_pixels", 300)),
        band_min_area=int(raw.get("band_min_area", 80)),
        center_offset=float(raw.get("center_offset", 0.0)),
        out_tol_px=float(raw.get("out_tol_px", 30.0)),
        in_tol_px=float(raw.get("in_tol_px", 15.0)),
        forward_pwm=int(raw.get("forward_pwm", 150)),
        max_pwm=int(raw.get("max_pwm", 175)),
        min_pwm=int(raw.get("min_pwm", 130)),
        pivot_pwm=int(raw.get("pivot_pwm", 135)),
        max_pwm_step=int(raw.get("max_pwm_step", 40)),
        pid=pid,
        settle_s=float(raw.get("settle_s", 0.35)),
        recentre_timeout_s=float(raw.get("recentre_timeout_s", 12.0)),
        line_loss_grace_frames=int(raw.get("line_loss_grace_frames", 2)),
        stop_cm=int(raw.get("stop_cm", 20)),
        cmd_ms=int(raw.get("cmd_ms", 200)),
        frame_timeout_s=float(raw.get("frame_timeout_s", 0.5)),
        web_host=str(raw.get("web_host", "127.0.0.1")).strip(),
        web_port=int(raw.get("web_port", 8080)),
    )


def validate_camera_source(camera: str) -> int | str:
    """Validate camera index, V4L2 device, test video file, or local HTTP MJPEG stream."""
    cleaned = camera.strip()
    if not cleaned or any(ord(ch) < 32 for ch in cleaned):
        raise ValueError("Camera source cannot be empty or contain control characters")
    if cleaned.isdigit():
        idx = int(cleaned)
        if not (0 <= idx <= 16):
            raise ValueError("Camera index must be 0..16")
        return idx
    if cleaned.startswith(("http://", "https://")):
        parsed = urllib.parse.urlparse(cleaned)
        if (
            parsed.scheme != "http"
            or parsed.hostname not in {"127.0.0.1", "localhost"}
            or parsed.username is not None
            or parsed.password is not None
            or parsed.query
            or parsed.fragment
            or any(ch.isspace() for ch in cleaned)
        ):
            raise ValueError(f"Unsafe or non-loopback camera URL: {camera!r}")
        return cleaned
    if cleaned.startswith("/dev/"):
        if not _V4L_RE.match(cleaned) or ".." in cleaned:
            raise ValueError(f"Unsafe characters in V4L2 device path: {camera!r}")
        return cleaned
    if cleaned.startswith(("\\\\", "//")):
        raise ValueError(f"Network UNC camera paths are not allowed: {camera!r}")
    p = pathlib.Path(cleaned)
    if p.suffix.lower() in _VIDEO_EXTS and ".." not in p.parts:
        return cleaned
    raise ValueError(f"Unsupported or unsafe camera source: {camera!r}")


def validate_serial_port(port: str) -> str:
    """Validate serial port identifier against safe device naming patterns."""
    cleaned = port.strip()
    if not _PORT_RE.match(cleaned):
        raise ValueError(f"Invalid serial port format: {port!r}")
    return cleaned
