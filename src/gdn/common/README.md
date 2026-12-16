# common/

Shared types and frame math. Everything else depends on this, so write it first (M1).

**Already written (glue):** `types.py` (SensorFrame, NavState, Setpoint, MotorCommands) and
`scenario.py` (YAML loader).
**You write:** `frames.py`: `wrap_angle` and `rpy_to_matrix`. Tests: `tests/test_frames.py`.

## Frame conventions

| Frame | Axes | Notes |
|---|---|---|
| World | ENU: x east, y north, z up | Webots world, GPS output |
| Body | FLU: x forward, y left, z up | |

Euler angles are Z-Y-X: `R_body_to_world = Rz(yaw) @ Ry(pitch) @ Rx(roll)`.
Positive yaw = turn left. Positive pitch = nose down. Positive roll = right side down.

TODO(you): confirm in the simulator that Webots' `InertialUnit` roll/pitch/yaw really follow
these signs (tilt the drone in the scene tree and print the values). If not, convert in
`sensors/webots_sensors.py` and nowhere else. Most estimation bugs are frame bugs.
