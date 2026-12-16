"""Motor mixing. STUB: you implement it (tests/test_mixer.py).

The four motors on a quad:

            forward (+x)
      front_left   front_right
            \\       /
             \\     /
             /     \\
            /       \\
      rear_left    rear_right

The mixer turns four *abstract* commands into four motor demands:

  thrust      collective lift, same on all four (this is the hover value plus altitude control)
  roll_input  positive -> LEFT motors faster, RIGHT slower  => positive roll (right side down)
  pitch_input positive -> REAR motors faster, FRONT slower  => positive pitch (nose down)
  yaw_input   positive -> front_left and rear_right faster,
                          front_right and rear_left slower  => intended: positive yaw (turn left)

So "positive input = positive rotation about that axis", which keeps the attitude loop a
plain kp*(command - angle) - kd*rate. Each of roll/pitch/yaw must leave the *sum* of the four
motors unchanged, so attitude corrections don't change total lift.

The roll and pitch signs follow from geometry (see common/frames.py). The yaw one depends on
which way each propeller spins, so it is UNVERIFIED: check in the simulator that a positive
yaw command turns the drone left. If it turns the wrong way, flip yaw here AND in the test.
control/actuators.py handles the propeller spin directions, so you don't.
"""

from __future__ import annotations

from gdn.common.types import MotorCommands


def mix(thrust: float, roll_input: float, pitch_input: float, yaw_input: float) -> MotorCommands:
    """Combine collective thrust and the three attitude commands into four motor demands."""
    raise NotImplementedError("TODO(M1): control/mixer.py mix")
