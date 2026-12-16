"""Webots sensor adapter for the Mavic 2 Pro. Glue (FR-6, minimal version for M1).

Reads GPS, the inertial unit and the gyro. Noise models, the GPS denied/spoofed switch, camera,
compass, accelerometer and rangefinder come in later milestones.

Never uses the Supervisor (NFR-4).
"""

from __future__ import annotations

from typing import Any

import numpy as np

from gdn.common.types import SensorFrame


class MavicSensors:
    def __init__(self, robot: Any, timestep_ms: int) -> None:
        self._gps = robot.getDevice("gps")
        self._imu = robot.getDevice("inertial unit")
        self._gyro = robot.getDevice("gyro")
        for dev in (self._gps, self._imu, self._gyro):
            dev.enable(timestep_ms)

    def read(self, t: float) -> SensorFrame:
        """Read all sensors for the current step. Call after `robot.step()`."""
        return SensorFrame(
            t=t,
            rpy=np.array(self._imu.getRollPitchYaw(), dtype=float),
            gyro=np.array(self._gyro.getValues(), dtype=float),
            gps_position=np.array(self._gps.getValues(), dtype=float),
            gps_velocity=np.array(self._gps.getSpeedVector(), dtype=float),
        )
