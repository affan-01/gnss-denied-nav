"""M1: waypoint follower (guidance/waypoints.py)."""

import math

import numpy as np
import pytest
from conftest import todo_stub

from gdn.common.types import NavState
from gdn.guidance.waypoints import WaypointFollower

pytestmark = todo_stub


def state_at(x: float, y: float, z: float) -> NavState:
    zero = np.zeros(3)
    return NavState(t=0.0, position=np.array([x, y, z]), velocity=zero, rpy=zero, gyro=zero)


def follower(wps: list[list[float]], radius: float = 1.0, speed: float = 3.0) -> WaypointFollower:
    return WaypointFollower(np.array(wps, dtype=float), radius, speed)


def test_targets_first_waypoint_with_cruise_velocity_toward_it() -> None:
    f = follower([[10, 0, 5]])
    sp = f.update(state_at(0, 0, 5))
    assert sp.position == pytest.approx([10, 0, 5])
    assert sp.velocity_ff == pytest.approx([3, 0, 0])
    assert sp.yaw == pytest.approx(0.0)
    assert not f.done


def test_yaw_points_toward_waypoint() -> None:
    f = follower([[0, 10, 5]])
    assert f.update(state_at(0, 0, 5)).yaw == pytest.approx(math.pi / 2)


def test_advances_when_inside_acceptance_radius() -> None:
    f = follower([[10, 0, 5], [10, 10, 5]], radius=1.0)
    f.update(state_at(0, 0, 5))
    sp = f.update(state_at(9.5, 0, 5))  # 0.5 m from waypoint 1
    assert sp.position == pytest.approx([10, 10, 5])
    assert not f.done


def test_does_not_advance_outside_radius() -> None:
    f = follower([[10, 0, 5], [10, 10, 5]], radius=1.0)
    sp = f.update(state_at(8.0, 0, 5))
    assert sp.position == pytest.approx([10, 0, 5])


def test_done_after_last_waypoint_and_holds_there() -> None:
    f = follower([[10, 0, 5]], radius=1.0)
    sp = f.update(state_at(10, 0, 5))
    assert f.done
    assert sp.position == pytest.approx([10, 0, 5])
    assert sp.velocity_ff == pytest.approx([0, 0, 0])
    assert f.update(state_at(10.2, 0, 5)).position == pytest.approx([10, 0, 5])


def test_keeps_yaw_when_waypoint_is_almost_overhead() -> None:
    f = WaypointFollower(np.array([[0.0, 0.0, 20.0]]), 1.0, 3.0, initial_yaw=1.2)
    assert f.update(state_at(0, 0, 5)).yaw == pytest.approx(1.2)
