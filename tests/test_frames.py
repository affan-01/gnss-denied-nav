"""M1: frame math (common/frames.py). Conventions are in that module's docstring."""

import math

import numpy as np
import pytest
from conftest import todo_stub

from gdn.common.frames import rpy_to_matrix, wrap_angle

pytestmark = todo_stub


@pytest.mark.parametrize(
    ("angle", "expected"),
    [
        (0.0, 0.0),
        (math.pi / 2, math.pi / 2),
        (3 * math.pi / 2, -math.pi / 2),
        (-3 * math.pi / 2, math.pi / 2),
        (2 * math.pi, 0.0),
        (math.radians(358), math.radians(-2)),
    ],
)
def test_wrap_angle(angle: float, expected: float) -> None:
    assert wrap_angle(angle) == pytest.approx(expected, abs=1e-9)


def test_wrap_angle_stays_in_range() -> None:
    for a in np.linspace(-20, 20, 401):
        assert -math.pi - 1e-12 <= wrap_angle(float(a)) <= math.pi + 1e-12


def test_yaw_90_maps_body_x_to_world_y() -> None:
    R = rpy_to_matrix(0.0, 0.0, math.pi / 2)
    assert R @ np.array([1.0, 0, 0]) == pytest.approx([0, 1, 0], abs=1e-12)


def test_positive_pitch_is_nose_down() -> None:
    p = math.radians(30)
    R = rpy_to_matrix(0.0, p, 0.0)
    assert R @ np.array([1.0, 0, 0]) == pytest.approx([math.cos(p), 0, -math.sin(p)], abs=1e-12)


def test_positive_roll_is_right_side_down() -> None:
    R = rpy_to_matrix(math.pi / 2, 0.0, 0.0)
    # the body's left axis (+y) swings up to world +z; the right side goes down
    assert R @ np.array([0, 1.0, 0]) == pytest.approx([0, 0, 1], abs=1e-12)


def test_rotation_matrix_is_orthonormal() -> None:
    rng = np.random.default_rng(0)
    for _ in range(20):
        r, p, y = rng.uniform(-math.pi, math.pi, 3)
        R = rpy_to_matrix(r, p, y)
        assert R @ R.T == pytest.approx(np.eye(3), abs=1e-12)
        assert np.linalg.det(R) == pytest.approx(1.0)


def test_zyx_composition_order() -> None:
    # yaw 90 deg then pitch 90 deg: body x ends up pointing straight down
    R = rpy_to_matrix(0.0, math.pi / 2, math.pi / 2)
    assert R @ np.array([1.0, 0, 0]) == pytest.approx([0, 0, -1], abs=1e-12)
