# control/

Cascaded PID: position -> velocity -> attitude -> motor mixing. FR-9, FR-11, FR-12.

**Already written (glue):** `flight_controller.py` (wires the loops), `params.py` (gains,
untested starting guesses), `actuators.py` (Webots motors + propeller spin signs).

**You write (stubs, in this order):**

1. `pid.py`: `PID` with anti-windup. Tests: `tests/test_pid.py`.
2. `mixer.py`: `mix()`. Tests: `tests/test_mixer.py`. Read the sign contract in its docstring.
3. `loops.py`: `AltitudeController`, then `AttitudeController`, then `HorizontalController`.
   No unit tests; you tune these in the simulator (see the main README, "M1 workflow").

Later (M8): the nav-source switch (GPS vs estimator) and the covariance-trace failsafe.

Takes a pose (from whichever source config says) and a setpoint; never ground truth.
Tip: get altitude hold working first, then attitude, then horizontal position.
