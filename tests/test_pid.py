"""M1: PID (control/pid.py)."""

import pytest
from conftest import todo_stub

from gdn.control.pid import PID

pytestmark = todo_stub


def test_proportional_only() -> None:
    assert PID(kp=2.0).step(3.0, 0.1) == pytest.approx(6.0)


def test_output_is_clamped() -> None:
    pid = PID(kp=10.0, out_min=-1.0, out_max=2.0)
    assert pid.step(5.0, 0.1) == pytest.approx(2.0)
    assert pid.step(-5.0, 0.1) == pytest.approx(-1.0)


def test_integral_accumulates() -> None:
    pid = PID(kp=0.0, ki=1.0)
    out = 0.0
    for _ in range(10):
        out = pid.step(1.0, 0.1)
    assert out == pytest.approx(1.0)


def test_first_step_has_no_derivative_kick() -> None:
    pid = PID(kp=0.0, kd=1.0)
    assert pid.step(5.0, 0.1) == pytest.approx(0.0)


def test_derivative_of_error() -> None:
    pid = PID(kp=0.0, kd=1.0)
    pid.step(0.0, 0.1)
    assert pid.step(1.0, 0.1) == pytest.approx(10.0)  # (1 - 0) / 0.1


def test_explicit_error_rate_overrides_differencing() -> None:
    pid = PID(kp=0.0, kd=2.0)
    pid.step(0.0, 0.1)
    assert pid.step(1.0, 0.1, error_rate=3.0) == pytest.approx(6.0)


def test_anti_windup_recovers_quickly() -> None:
    pid = PID(kp=0.0, ki=1.0, out_min=-0.5, out_max=0.5)
    for _ in range(1000):  # 100 s pinned against the upper limit
        pid.step(1.0, 0.1)
    out = 0.0
    for _ in range(10):  # 1 s of opposite error
        out = pid.step(-1.0, 0.1)
    assert out < 0.0  # without anti-windup the integral is ~100 and this stays at +0.5


def test_integral_limit() -> None:
    pid = PID(kp=0.0, ki=1.0, integral_limit=0.3)
    out = 0.0
    for _ in range(100):
        out = pid.step(1.0, 0.1)
    assert out == pytest.approx(0.3)


def test_reset_clears_state() -> None:
    pid = PID(kp=0.0, ki=1.0, kd=1.0)
    for _ in range(10):
        pid.step(1.0, 0.1)
    pid.reset()
    assert pid.step(0.0, 0.1) == pytest.approx(0.0)
