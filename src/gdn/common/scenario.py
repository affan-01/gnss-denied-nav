"""Scenario YAML loading (FR-2). Only the fields M1 needs; later milestones extend it."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

MODES = ("hover", "waypoints")
NAV_SOURCES = ("gps", "estimator")


@dataclass(frozen=True)
class Scenario:
    name: str
    seed: int
    mode: str  # "hover": take off and hold. "waypoints": take off, then fly the list.
    nav_source: str  # "gps" for M1. "estimator" arrives with the EKF.
    start_xy: tuple[float, float]
    start_yaw: float
    altitude: float
    waypoints: np.ndarray  # (N, 3) world ENU, z = altitude
    cruise_speed: float
    acceptance_radius: float
    hover_duration: float  # seconds to hold after takeoff in "hover" mode
    timeout: float  # abort the run after this many simulated seconds
    gps_loss_time: float | None = None
    control: dict[str, Any] = field(default_factory=dict)  # gain overrides, see ControlGains


def scenario_from_dict(d: dict[str, Any]) -> Scenario:
    def need(key: str) -> Any:
        if key not in d:
            raise ValueError(f"scenario is missing required key {key!r}")
        return d[key]

    mode = d.get("mode", "waypoints")
    if mode not in MODES:
        raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
    nav_source = d.get("nav_source", "gps")
    if nav_source not in NAV_SOURCES:
        raise ValueError(f"nav_source must be one of {NAV_SOURCES}, got {nav_source!r}")

    altitude = float(need("altitude"))
    if altitude <= 0:
        raise ValueError("altitude must be > 0")

    wp_xy = np.asarray(d.get("waypoints", []), dtype=float).reshape(-1, 2)
    if mode == "waypoints" and len(wp_xy) == 0:
        raise ValueError("mode 'waypoints' needs at least one waypoint")
    waypoints = np.column_stack([wp_xy, np.full(len(wp_xy), altitude)])

    start = d.get("start", {})
    sx, sy = start.get("xy", [0.0, 0.0])
    return Scenario(
        name=str(need("name")),
        seed=int(d.get("seed", 0)),
        mode=mode,
        nav_source=nav_source,
        start_xy=(float(sx), float(sy)),
        start_yaw=float(start.get("yaw", 0.0)),
        altitude=altitude,
        waypoints=waypoints,
        cruise_speed=float(d.get("cruise_speed", 3.0)),
        acceptance_radius=float(d.get("acceptance_radius", 1.0)),
        hover_duration=float(d.get("hover_duration", 20.0)),
        timeout=float(d.get("timeout", 300.0)),
        gps_loss_time=d.get("gps_loss_time"),
        control=dict(d.get("control") or {}),
    )


def load_scenario(path: str | Path) -> Scenario:
    with open(path, encoding="utf-8") as f:
        return scenario_from_dict(yaml.safe_load(f))
