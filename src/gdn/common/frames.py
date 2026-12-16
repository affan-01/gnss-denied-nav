"""Frame math. STUBS: you implement these (tests/test_frames.py says what "correct" means).

World = ENU (x east, y north, z up). Body = FLU (x forward, y left, z up).
Euler angles are Z-Y-X (yaw, then pitch, then roll), the aerospace convention:
    R_body_to_world = Rz(yaw) @ Ry(pitch) @ Rx(roll)
so `R @ v_body` gives that vector in the world frame.

Sign facts you'll rely on later (check them against the tests):
  * positive yaw   = turn left (counter-clockwise seen from above)
  * positive pitch = nose DOWN  (rotation about +y, and y points left)
  * positive roll  = right side down (rotation about +x)
"""

from __future__ import annotations

import numpy as np


def wrap_angle(angle: float) -> float:
    """Wrap an angle to [-pi, pi].

    Needed everywhere an angle error is computed (yaw error across the +-pi seam is the
    classic bug: a drone at yaw 179 deg told to face -179 deg should turn 2 deg, not 358).
    """
    raise NotImplementedError("TODO(M1): common/frames.py wrap_angle")


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Return the 3x3 rotation matrix R_body_to_world for Z-Y-X Euler angles.

    Hint: build Rx, Ry, Rz separately and multiply in the order given in the module docstring.
    The result must be orthonormal with determinant +1.
    """
    raise NotImplementedError("TODO(M1): common/frames.py rpy_to_matrix")
