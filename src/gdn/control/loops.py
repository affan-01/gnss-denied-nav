"""The three control loops. STUBS: you implement these.

These are the heart of M1. Build and tune them in this order (the scenario files and
`ControlGains.horizontal_enabled` let you test each stage on its own):

  1. AltitudeController  -> hover at a fixed height     (scenario m1_hover, horizontal off)
  2. AttitudeController  -> stay level, hold yaw        (same scenario)
  3. HorizontalController-> hold x/y, then fly legs     (m1_hover, then m1_square)

Common structure of every loop: a *cascade*. The outer loop turns a position error into a
velocity command, the inner loop turns a velocity error into the next thing down (thrust, or
a tilt angle). Inner loops must be faster than outer loops.

They never touch Webots and never see anything but `NavState` and `Setpoint` (NFR-4).
"""

from __future__ import annotations

from gdn.common.types import NavState, Setpoint
from gdn.control.params import ControlGains
from gdn.control.pid import PID  # noqa: F401  (you will use it below)


class AltitudeController:
    """Altitude hold: z error -> climb-rate command -> thrust *correction* around hover."""

    def __init__(self, gains: ControlGains) -> None:
        self.gains = gains
        # TODO(M1): create the PIDs you need (e.g. a P loop on altitude, a PI loop on climb rate).

    def step(self, state: NavState, setpoint: Setpoint, dt: float) -> float:
        """Return a thrust correction (added to `gains.hover_thrust` by FlightController).

        Hints:
          * Outer loop: climb_rate_cmd = clamp(alt_pos_kp * (z_target - z), +-max_climb_rate).
          * Inner loop: PID on (climb_rate_cmd - vz). The integral term learns the weight
            error if hover_thrust is slightly off.
          * Clamp the result to +-max_thrust_correction.
          * Optionally add setpoint.velocity_ff[2] as feed-forward.
        """
        raise NotImplementedError("TODO(M1): control/loops.py AltitudeController.step")


class HorizontalController:
    """Horizontal hold/track: xy error -> velocity command -> desired roll and pitch angles."""

    def __init__(self, gains: ControlGains) -> None:
        self.gains = gains
        # TODO(M1): create PIDs for the world-x and world-y velocity loops.

    def step(self, state: NavState, setpoint: Setpoint, dt: float) -> tuple[float, float]:
        """Return (roll_cmd, pitch_cmd) in radians: the tilt angles you want.

        Hints:
          * Outer: v_cmd = clamp(pos_kp_xy * (p_target - p), max_speed_xy) + setpoint.velocity_ff,
            all in the WORLD frame. Limit the speed magnitude, not each axis separately.
          * Inner: PID on world velocity error gives a desired world-frame acceleration-ish
            quantity (units are your choice; the gains absorb it).
          * Rotate that into the drone's *heading* frame (use gdn.common.frames.rpy_to_matrix
            with roll=pitch=0 and the current yaw, transposed), otherwise the drone flies the
            wrong way as soon as yaw != 0.
          * Body-forward demand becomes PITCH, body-left demand becomes ROLL. Mind the signs:
            positive pitch is nose DOWN, so to accelerate forward the pitch command is
            positive. Positive roll is right-side down, so to accelerate left the roll command
            is NEGATIVE. Clamp both to +-max_tilt.
        """
        raise NotImplementedError("TODO(M1): control/loops.py HorizontalController.step")


class AttitudeController:
    """Angle + rate loops: desired roll/pitch/yaw -> roll/pitch/yaw motor inputs for the mixer."""

    def __init__(self, gains: ControlGains) -> None:
        self.gains = gains
        # TODO(M1): yaw has its own gains (yaw_kp, yaw_kd); roll and pitch share att_kp/att_kd.

    def step(
        self,
        state: NavState,
        roll_cmd: float,
        pitch_cmd: float,
        yaw_cmd: float,
        dt: float,
    ) -> tuple[float, float, float]:
        """Return (roll_input, pitch_input, yaw_input), fed straight into `mixer.mix`.

        Hints:
          * roll_input  = att_kp * (roll_cmd - roll)   - att_kd * p   (p = state.gyro[0])
            and the same shape for pitch with q = state.gyro[1]. This works directly because
            the mixer is defined so that positive input = positive rotation.
          * yaw uses wrap_angle(yaw_cmd - yaw) so it takes the short way round, and r = gyro[2].
          * The -kd*rate term is the damping: it opposes the current rotation.
          * Clamp each to +-max_attitude_input.
        """
        raise NotImplementedError("TODO(M1): control/loops.py AttitudeController.step")
