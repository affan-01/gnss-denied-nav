"""A single-axis PID. STUB: you implement it (tests/test_pid.py).

Every loop in the cascade (altitude, horizontal velocity, attitude) is one of these.
"""

from __future__ import annotations

import math


class PID:
    """output = kp*e + ki*integral(e) + kd*de/dt, clamped to [out_min, out_max].

    Requirements (all covered by tests):
      * First call has no derivative term (there's no previous error yet, so no kick).
      * If `error_rate` is passed to `step`, use it as de/dt instead of differencing. That
        is how you use a gyro or a velocity measurement as the D term: less noisy.
      * Anti-windup: when the output is saturated, the integral must not keep growing in the
        direction that pushes further into saturation. Otherwise, after a long climb the
        integral is huge and the drone overshoots for ages.
      * `integral_limit` (if given) clamps |integral term| as a second safety net.
      * `reset()` clears integral and derivative history (call it on mode changes).
    """

    def __init__(
        self,
        kp: float,
        ki: float = 0.0,
        kd: float = 0.0,
        out_min: float = -math.inf,
        out_max: float = math.inf,
        integral_limit: float | None = None,
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.integral_limit = integral_limit
        self.reset()

    def reset(self) -> None:
        """Forget the integral and the previous error."""
        raise NotImplementedError("TODO(M1): control/pid.py PID.reset")

    def step(self, error: float, dt: float, error_rate: float | None = None) -> float:
        """Advance one control tick and return the clamped output."""
        raise NotImplementedError("TODO(M1): control/pid.py PID.step")
