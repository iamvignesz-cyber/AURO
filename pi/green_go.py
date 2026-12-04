#!/usr/bin/env python3
"""Entrypoint wrapper for the modular pi/robot package."""
from __future__ import annotations

import pathlib
import sys

_PI_DIR = pathlib.Path(__file__).resolve().parent
if str(_PI_DIR) not in sys.path:
    sys.path.insert(0, str(_PI_DIR))

from robot.config import RobotConfig, load_config, validate_camera_source, validate_serial_port  # noqa: E402
from robot.control import PidController, clamp_pwm, ramp_pwm, step_fsm  # noqa: E402
from robot.hud import STATE  # noqa: E402
from robot.hud import HudHandler as Handler  # noqa: E402
from robot.hud import render_hud_jpeg as render  # noqa: E402
from robot.hud import start_hud_server as start_web  # noqa: E402
from robot.main import Cam, main, parse_args  # noqa: E402
from robot.serial_link import DummyUno, Uno, parse_uno_line, serial  # noqa: E402
from robot.vision import VisionTracker, band_cx, find_tape, find_tape_detailed  # noqa: E402

_DEFAULT_CFG = RobotConfig()
W = _DEFAULT_CFG.width
H = _DEFAULT_CFG.height
NEAR_TOP = _DEFAULT_CFG.near_top
NEAR_BOT = _DEFAULT_CFG.near_bot
FAR_TOP = _DEFAULT_CFG.far_top
FAR_BOT = _DEFAULT_CFG.far_bot
MIN_PWM = _DEFAULT_CFG.min_pwm
MAX_PWM = _DEFAULT_CFG.max_pwm
PIVOT_PWM = _DEFAULT_CFG.pivot_pwm
FORWARD_PWM = _DEFAULT_CFG.forward_pwm
OUT_TOL = _DEFAULT_CFG.out_tol_px
IN_TOL = _DEFAULT_CFG.in_tol_px
STOP_CM = _DEFAULT_CFG.stop_cm
CMD_MS = _DEFAULT_CFG.cmd_ms

__all__ = [
    "Cam",
    "DummyUno",
    "Handler",
    "PidController",
    "RobotConfig",
    "STATE",
    "Uno",
    "VisionTracker",
    "band_cx",
    "clamp_pwm",
    "find_tape",
    "find_tape_detailed",
    "load_config",
    "main",
    "parse_args",
    "parse_uno_line",
    "ramp_pwm",
    "render",
    "serial",
    "start_web",
    "step_fsm",
    "validate_camera_source",
    "validate_serial_port",
]

if __name__ == "__main__":
    main()
