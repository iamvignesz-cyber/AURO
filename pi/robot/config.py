"""Configuration dataclasses and strict input validators."""
from __future__ import annotations

import json
import pathlib
import re
from dataclasses import dataclass, field
from typing import Any

DEFAULT_CONFIG_PATH = pathlib.Path(__file__).resolve().parent.parent / "config.json"
_PORT_RE = re.compile(r"^(?:auto|/dev/tty(?:ACM|USB|S|AMA)\d+|/dev/pts/\d+|COM\d+)$")


@dataclass(frozen=True)
class PidConfig:
    """PID steering controller parameters."""

    kp: float = 0.28
    ki: float = 0.015
    kd: float = 0.08
    integral_limit: float = 180.0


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
        if not (1 <= self.cmd_ms <= 500):
            raise ValueError("cmd_ms must be within 1..500 ms watchdog")
        if not (1 <= self.web_port <= 65535):
            raise ValueError("web_port must be 1..65535")


def load_config(path: str | pathlib.Path | None = None) -> RobotConfig:
    """Load and validate RobotConfig from JSON file."""
    cfg_path = pathlib.Path(path) if path else DEFAULT_CONFIG_PATH
    with open(cfg_path, "r", encoding="utf-8") as fh:
        raw: dict[str, Any] = json.load(fh)
    pid_raw = raw.get("pid", {})
    pid = PidConfig(
        kp=float(pid_raw.get("kp", 0.28)),
        ki=float(pid_raw.get("ki", 0.015)),
        kd=float(pid_raw.get("kd", 0.08)),
        integral_limit=float(pid_raw.get("integral_limit", 180.0)),
    )
    lo = tuple(int(x) for x in raw.get("green_lo", [35, 55, 45]))
    hi = tuple(int(x) for x in raw.get("green_hi", [95, 255, 255]))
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
        web_host=str(raw.get("web_host", "127.0.0.1")),
        web_port=int(raw.get("web_port", 8080)),
    )


def validate_camera_source(camera: str) -> int | str:
    """Validate camera index, V4L2 device, test video file, or local HTTP MJPEG stream."""
    cleaned = camera.strip()
    if not cleaned:
        raise ValueError("Camera source cannot be empty")
    if cleaned.isdigit():
        idx = int(cleaned)
        if not (0 <= idx <= 16):
            raise ValueError("Camera index must be 0..16")
        return idx
    if cleaned.startswith(("http://127.0.0.1", "http://localhost")):
        if any(ch in cleaned for ch in ("@", "?", "#", " ")):
            raise ValueError(f"Unsafe query/credential characters in camera URL: {camera!r}")
        return cleaned
    if cleaned.startswith("/dev/v4l/") or cleaned.startswith("/dev/video"):
        if ".." in cleaned or any(ch in cleaned for ch in (" ", ";", "&", "|", "$")):
            raise ValueError(f"Unsafe characters in V4L2 device path: {camera!r}")
        return cleaned
    p = pathlib.Path(cleaned)
    if p.suffix.lower() in {".avi", ".mp4", ".mkv", ".mjpg"} and ".." not in p.parts:
        return cleaned
    raise ValueError(f"Unsupported or unsafe camera source: {camera!r}")


def validate_serial_port(port: str) -> str:
    """Validate serial port identifier against safe device naming patterns."""
    cleaned = port.strip()
    if not _PORT_RE.match(cleaned):
        raise ValueError(f"Invalid serial port format: {port!r}")
    return cleaned
