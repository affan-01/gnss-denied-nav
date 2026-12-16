"""Wires the three loops and the mixer together. Glue: no tuning logic lives here."""

from __future__ import annotations

from gdn.common.types import MotorCommands, NavState, Setpoint
from gdn.control.loops import AltitudeController, AttitudeController, HorizontalController
from gdn.control.mixer import mix
from gdn.control.params import ControlGains


class FlightController:
    """NavState + Setpoint -> four motor commands.

    Data flow:
        Setpoint, NavState
          -> AltitudeController   -> thrust correction
          -> HorizontalController -> desired roll, pitch
          -> AttitudeController   -> roll/pitch/yaw inputs
          -> mix(hover_thrust + correction, ...) -> MotorCommands
    """

    def __init__(self, gains: ControlGains) -> None:
        self.gains = gains
        self.altitude = AltitudeController(gains)
        self.horizontal = HorizontalController(gains)
        self.attitude = AttitudeController(gains)

    def step(self, state: NavState, setpoint: Setpoint, dt: float) -> MotorCommands:
        thrust = self.gains.hover_thrust + self.altitude.step(state, setpoint, dt)
        if self.gains.horizontal_enabled:
            roll_cmd, pitch_cmd = self.horizontal.step(state, setpoint, dt)
        else:
            roll_cmd, pitch_cmd = 0.0, 0.0
        roll_in, pitch_in, yaw_in = self.attitude.step(state, roll_cmd, pitch_cmd, setpoint.yaw, dt)
        return mix(thrust, roll_in, pitch_in, yaw_in)
