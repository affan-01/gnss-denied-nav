"""Webots motor adapter for the Mavic 2 Pro. Glue.

The four propellers are velocity-controlled motors. Two of them must spin the opposite way to
the other two (to cancel torque), so their Webots velocity is negated here. Everything above
this layer works with positive, same-direction "thrust demands" (see MotorCommands).

Spin signs below follow Webots' own mavic2pro example controller. UNVERIFIED in this repo
until M1 flies: if the drone spins up wildly or won't lift, check these first.
"""

from __future__ import annotations

from typing import Any

from gdn.common.types import MotorCommands

# (device name, sign applied to the demand)
_PROPELLERS = {
    "front_left": ("front left propeller", +1.0),
    "front_right": ("front right propeller", -1.0),
    "rear_left": ("rear left propeller", -1.0),
    "rear_right": ("rear right propeller", +1.0),
}


class MavicMotors:
    def __init__(self, robot: Any) -> None:
        self._motors = {}
        for key, (name, sign) in _PROPELLERS.items():
            motor = robot.getDevice(name)
            motor.setPosition(float("inf"))  # velocity-control mode
            motor.setVelocity(0.0)
            self._motors[key] = (motor, sign)

    def apply(self, cmd: MotorCommands) -> None:
        for key, (motor, sign) in self._motors.items():
            motor.setVelocity(sign * max(0.0, getattr(cmd, key)))

    def stop(self) -> None:
        for motor, _ in self._motors.values():
            motor.setVelocity(0.0)
