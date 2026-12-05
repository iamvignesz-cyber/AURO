"""The Python controller must keep matching the vectors the browser simulator is tested against."""
from __future__ import annotations

import json
import pathlib
import sys

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "pi"))

from robot.control import clamp_pwm, ramp_pwm, step_fsm  # noqa: E402

VECTORS = json.loads((REPO_ROOT / "tests" / "fixtures" / "control_parity.json").read_text(encoding="utf-8"))


def test_pwm_vectors() -> None:
    for value, expected in VECTORS["clamp"]:
        assert clamp_pwm(value) == expected
    for prev, target, expected in VECTORS["ramp"]:
        assert ramp_pwm(prev, target) == expected


def test_fsm_vectors() -> None:
    for case in VECTORS["fsm"]:
        mode, action, status, _ = step_fsm(case["mode"], 2, case["err"], 0.0)
        ms = action[3] if action and action[0] == "MOVE" else None
        assert (mode, status, ms) == (case["nextMode"], case["status"], case["ms"])
