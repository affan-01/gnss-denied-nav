"""M1: motor mixer (control/mixer.py). Sign contract is in that module's docstring."""

import pytest
from conftest import todo_stub

from gdn.common.types import MotorCommands
from gdn.control.mixer import mix

pytestmark = todo_stub


def _total(m: MotorCommands) -> float:
    return m.front_left + m.front_right + m.rear_left + m.rear_right


def test_pure_thrust_is_equal_on_all_motors() -> None:
    m = mix(70.0, 0.0, 0.0, 0.0)
    assert (m.front_left, m.front_right, m.rear_left, m.rear_right) == pytest.approx([70.0] * 4)


def test_positive_roll_speeds_up_left_motors() -> None:
    m = mix(70.0, 2.0, 0.0, 0.0)
    assert m.front_left > 70.0 and m.rear_left > 70.0
    assert m.front_right < 70.0 and m.rear_right < 70.0
    assert _total(m) == pytest.approx(280.0)


def test_positive_pitch_speeds_up_rear_motors() -> None:
    m = mix(70.0, 0.0, 2.0, 0.0)
    assert m.rear_left > 70.0 and m.rear_right > 70.0
    assert m.front_left < 70.0 and m.front_right < 70.0
    assert _total(m) == pytest.approx(280.0)


def test_positive_yaw_speeds_up_front_left_and_rear_right() -> None:
    m = mix(70.0, 0.0, 0.0, 2.0)
    assert m.front_left > 70.0 and m.rear_right > 70.0
    assert m.front_right < 70.0 and m.rear_left < 70.0
    assert _total(m) == pytest.approx(280.0)


def test_inputs_combine_linearly() -> None:
    a, b, c = mix(70.0, 1.0, 0.0, 0.0), mix(70.0, 0.0, 2.0, 0.0), mix(70.0, 0.0, 0.0, 3.0)
    s = mix(70.0, 1.0, 2.0, 3.0)
    for k in ("front_left", "front_right", "rear_left", "rear_right"):
        expected = 70.0 + sum(getattr(x, k) - 70.0 for x in (a, b, c))
        assert getattr(s, k) == pytest.approx(expected)
