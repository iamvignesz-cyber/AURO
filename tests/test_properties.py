"""Property-based fuzz tests for the serial parser and PWM safety envelope."""
from __future__ import annotations

import pathlib
import sys

import pytest

pytest.importorskip("hypothesis")

from hypothesis import given, settings  # noqa: E402
from hypothesis import strategies as st  # noqa: E402

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "pi"))

import green_go  # noqa: E402


@given(st.text(max_size=120))
@settings(max_examples=80)
def test_parse_uno_line_never_crashes(text: str) -> None:
    dist, state = green_go.parse_uno_line(text)
    if dist is not None:
        assert -1 <= dist <= 400
    if state is not None:
        assert 2 <= len(state) <= 24


@given(st.integers(-1000, 1000), st.integers(-1000, 1000))
@settings(max_examples=80)
def test_clamp_and_ramp_invariants(prev: int, target: int) -> None:
    clamped = green_go.clamp_pwm(target)
    assert abs(clamped) <= green_go.MAX_PWM
    assert clamped == 0 or abs(clamped) >= green_go.MIN_PWM
    ramped = green_go.ramp_pwm(prev, target)
    assert abs(ramped) <= green_go.MAX_PWM
    if prev and target and (prev > 0) != (target > 0):
        assert ramped == 0
