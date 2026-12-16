"""Plain data types passed between sensors, guidance, control and (later) the estimator.

Conventions (see common/README.md): world = ENU (x east, y north, z up), body = FLU
(x forward, y left, z up). Angles in radians, distances in metres, time in seconds of
simulation time.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


def _vec3(x: float = 0.0, y: float = 0.0, z: float = 0.0) -> np.ndarray:
    return np.array([x, y, z], dtype=float)


@dataclass(frozen=True)
class SensorFrame:
    """One timestamped set of raw sensor readings. `gps_*` is None when GPS is denied."""

    t: float
    rpy: np.ndarray  # roll, pitch, yaw from the inertial unit (world frame angles)
    gyro: np.ndarray  # body angular rate [p, q, r]
    gps_position: np.ndarray | None = None  # world ENU
    gps_velocity: np.ndarray | None = None  # world ENU


@dataclass(frozen=True)
class NavState:
    """The state the flight controller consumes, from GPS now and from the EKF later (FR-11)."""

    t: float
    position: np.ndarray  # world ENU
    velocity: np.ndarray  # world ENU
    rpy: np.ndarray  # roll, pitch, yaw
    gyro: np.ndarray  # body angular rate [p, q, r]

    @property
    def yaw(self) -> float:
        return float(self.rpy[2])


@dataclass(frozen=True)
class Setpoint:
    """What guidance asks of control."""

    position: np.ndarray  # world ENU target
    yaw: float = 0.0
    velocity_ff: np.ndarray = field(default_factory=_vec3)  # feed-forward world velocity


@dataclass(frozen=True)
class MotorCommands:
    """Per-motor thrust demand, in motor-velocity units (rad/s). Always positive.

    Spin direction (two propellers turn the other way) is handled by the actuator adapter,
    so everything above it can treat all four the same way.
    """

    front_left: float
    front_right: float
    rear_left: float
    rear_right: float
