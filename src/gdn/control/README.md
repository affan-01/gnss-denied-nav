# control/

Cascaded PID: position → velocity → attitude → motor mixing. FR-9, FR-11, FR-12.

**You'll write:** a PID class (with anti-windup), the cascade, the Mavic motor mixer, and the
nav-source switch (GPS vs estimator) and the covariance-trace failsafe (hover on high uncertainty).

Takes a pose (from whichever source config says) and a setpoint; never ground truth.
Tip: get altitude hold working first, then attitude, then horizontal position.
