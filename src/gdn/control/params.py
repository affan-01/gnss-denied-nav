"""Controller gains. Glue, not a learning stub.

IMPORTANT: these numbers are untested STARTING GUESSES. `hover_thrust` and the attitude gains
follow the scale of Webots' own Mavic example (motor-velocity units, rad/s). Everything else
is a plausible first value. Expect to retune all of it in the simulator. Override any of them
from a scenario YAML under `control:`.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
from typing import Any


@dataclass
class ControlGains:
    # Collective thrust that roughly balances weight (Mavic 2 Pro, from the Webots example).
    hover_thrust: float = 68.5

    # Altitude: position error -> climb-rate command -> thrust correction.
    max_climb_rate: float = 2.0  # m/s
    alt_pos_kp: float = 1.0
    alt_vel_kp: float = 10.0
    alt_vel_ki: float = 2.0
    max_thrust_correction: float = 20.0

    # Horizontal: position error -> velocity command -> desired tilt angle.
    pos_kp_xy: float = 0.8
    vel_kp_xy: float = 0.25
    vel_ki_xy: float = 0.02
    vel_kd_xy: float = 0.0
    max_speed_xy: float = 5.0  # m/s, upper cap (guidance's cruise speed is usually lower)
    max_tilt: float = 0.35  # rad (~20 deg)

    # Attitude: angle error -> motor input (motor-velocity units per rad, per rad/s).
    att_kp: float = 50.0  # roll and pitch angle gain
    att_kd: float = 1.0  # roll and pitch rate damping (uses the gyro)
    yaw_kp: float = 2.0
    yaw_kd: float = 1.0
    max_attitude_input: float = 15.0

    # Debug switch: with False, roll/pitch commands are zero, so you can get altitude and
    # attitude working before the horizontal loop exists.
    horizontal_enabled: bool = True

    @classmethod
    def from_dict(cls, overrides: dict[str, Any]) -> ControlGains:
        known = {f.name for f in fields(cls)}
        unknown = set(overrides) - known
        if unknown:
            raise ValueError(f"unknown control gains: {sorted(unknown)}; known: {sorted(known)}")
        return cls(**overrides)
