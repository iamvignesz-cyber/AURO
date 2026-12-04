"""Modular robot package for 4WD green line following."""
from robot.config import PidConfig, RobotConfig, load_config, validate_camera_source, validate_serial_port
from robot.control import PidController, clamp_pwm, ramp_pwm, step_fsm
from robot.hud import HudHandler, HudState, render_hud_jpeg, start_hud_server
from robot.serial_link import DummyUno, Uno
from robot.vision import VisionTracker, band_cx, find_tape, find_tape_detailed

__all__ = [
    "PidConfig",
    "RobotConfig",
    "load_config",
    "validate_camera_source",
    "validate_serial_port",
    "PidController",
    "clamp_pwm",
    "ramp_pwm",
    "step_fsm",
    "HudHandler",
    "HudState",
    "render_hud_jpeg",
    "start_hud_server",
    "DummyUno",
    "Uno",
    "VisionTracker",
    "band_cx",
    "find_tape",
    "find_tape_detailed",
]
