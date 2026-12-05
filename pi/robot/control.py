"""PID steering, PWM safety clamping, slew-rate ramping, and FSM transitions."""
from __future__ import annotations

import math
from typing import Literal, Union

from robot.config import RobotConfig

_CFG = RobotConfig()
Action = Union[tuple[Literal["STOP"]], tuple[Literal["MOVE"], float, float, int], None]


def clamp_pwm(
    v: float,
    min_pwm: int = _CFG.min_pwm,
    max_pwm: int = _CFG.max_pwm,
) -> int:
    """Clamp motor PWM to [-max_pwm, max_pwm] and enforce min_pwm deadzone."""
    if not math.isfinite(v):
        return 0
    iv = int(max(-max_pwm, min(max_pwm, round(v))))
    if iv == 0:
        return 0
    return iv if abs(iv) >= min_pwm else (min_pwm if iv > 0 else -min_pwm)


def ramp_pwm(
    prev_pwm: int,
    target_pwm: float,
    max_step: int = _CFG.max_pwm_step,
    min_pwm: int = _CFG.min_pwm,
    max_pwm: int = _CFG.max_pwm,
) -> int:
    """Limit PWM slew rate and force zero-crossing before reversing motor direction."""
    if not math.isfinite(target_pwm):
        return 0
    target_int = int(round(target_pwm))
    if target_int == 0:
        return 0
    if prev_pwm != 0 and (prev_pwm > 0) != (target_int > 0):
        return 0
    delta = target_int - prev_pwm
    if abs(delta) <= max_step:
        return clamp_pwm(target_int, min_pwm=min_pwm, max_pwm=max_pwm)
    stepped = prev_pwm + (max_step if delta > 0 else -max_step)
    return clamp_pwm(stepped, min_pwm=min_pwm, max_pwm=max_pwm)


class PidController:
    """Discrete PID controller with anti-windup integral clamping."""

    def __init__(self, kp: float, ki: float, kd: float, integral_limit: float = 180.0) -> None:
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_limit = float(integral_limit)
        self.integral = 0.0
        self.prev_err: float | None = None

    def reset(self) -> None:
        """Reset integral accumulator and derivative history."""
        self.integral = 0.0
        self.prev_err = None

    def update(self, err: float, dt: float = 0.033) -> float:
        """Compute PID steering correction for current lateral error."""
        if not math.isfinite(err) or not math.isfinite(dt):
            self.reset()
            return 0.0
        clamped_dt = max(0.005, min(0.25, float(dt)))
        self.integral = max(
            -self.integral_limit,
            min(self.integral_limit, self.integral + err * clamped_dt),
        )
        deriv = 0.0 if self.prev_err is None else (err - self.prev_err) / clamped_dt
        self.prev_err = err
        return self.kp * err + self.ki * self.integral + self.kd * deriv


def step_fsm(
    mode: str,
    green_count: int,
    err: float,
    recentre_elapsed: float,
    steer_corr: float | None = None,
    cfg: RobotConfig = _CFG,
) -> tuple[str, Action, str, float]:
    """Compute next (mode, action, status, extra_sleep_s) from current vision state."""
    if green_count < 2:
        return "GO", ("STOP",), "NO GREEN - STOPPED", 0.0
    if mode == "GO":
        if abs(err) > cfg.out_tol_px:
            return "RECENTRE", ("STOP",), f"OFF CENTRE error={err:+.0f} - STOP", 0.0
        corr = (cfg.pid.kp * err) if steer_corr is None else float(steer_corr)
        return (
            "GO",
            ("MOVE", cfg.forward_pwm + corr, cfg.forward_pwm - corr, cfg.cmd_ms),
            f"ON TAPE - FORWARD error={err:+.0f}",
            0.0,
        )
    if abs(err) <= cfg.in_tol_px:
        return "GO", None, f"CENTRED error={err:+.0f} - RESUMING", 0.0
    if recentre_elapsed > cfg.recentre_timeout_s:
        return "RECENTRE", ("STOP",), "CANNOT RECENTRE - STOPPED", 0.0
    direction = 1 if err > 0 else -1
    ms = int(min(100, 35 + 0.8 * abs(err)))
    return (
        "RECENTRE",
        ("MOVE", cfg.pivot_pwm * direction, -cfg.pivot_pwm * direction, ms),
        f"NUDGE error={err:+.0f} {'right' if direction > 0 else 'left'}",
        ms / 1000.0 + cfg.settle_s,
    )
