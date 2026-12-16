"""Scenario loading (common/scenario.py). This is glue, so these tests must pass today."""

from pathlib import Path

import pytest

from gdn.common.scenario import load_scenario, scenario_from_dict
from gdn.control.params import ControlGains

CONFIGS = Path(__file__).resolve().parents[1] / "configs" / "scenarios"


def test_square_scenario_loads() -> None:
    s = load_scenario(CONFIGS / "m1_square.yaml")
    assert s.mode == "waypoints"
    assert s.waypoints.shape == (4, 3)
    assert (s.waypoints[:, 2] == s.altitude).all()


def test_hover_scenario_loads() -> None:
    s = load_scenario(CONFIGS / "m1_hover.yaml")
    assert s.mode == "hover"
    assert len(s.waypoints) == 0


def test_missing_altitude_is_an_error() -> None:
    with pytest.raises(ValueError, match="altitude"):
        scenario_from_dict({"name": "x", "mode": "hover"})


def test_bad_mode_is_an_error() -> None:
    with pytest.raises(ValueError, match="mode"):
        scenario_from_dict({"name": "x", "mode": "loop", "altitude": 5})


def test_waypoint_mode_needs_waypoints() -> None:
    with pytest.raises(ValueError, match="waypoint"):
        scenario_from_dict({"name": "x", "mode": "waypoints", "altitude": 5})


def test_gain_overrides_apply_and_unknown_gains_are_rejected() -> None:
    assert ControlGains.from_dict({"alt_vel_kp": 12.0}).alt_vel_kp == 12.0
    with pytest.raises(ValueError, match="unknown"):
        ControlGains.from_dict({"not_a_gain": 1.0})
